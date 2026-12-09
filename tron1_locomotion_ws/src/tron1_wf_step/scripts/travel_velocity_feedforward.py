#!/usr/bin/env python3
"""Inactive SI-unit affine feedforward candidate outside official PF weights.

The snapshot base class is executed verbatim when FF is disabled or neutral.
No ROS, Gazebo, terrain, model state, force or ground-truth input is accepted.
"""
import math
from dataclasses import dataclass, fields
from baseline_travel_velocity_adapter import (
    AdapterConfig as BaselineConfig,
    TravelVelocityAdapter as BaselineAdapter,
    clip,
)


@dataclass
class AdapterConfig(BaselineConfig):
    feedforward_enabled: bool = False
    feedforward_gain_y: float = 1.0
    feedforward_gain_yaw: float = 1.0
    feedforward_bias_y: float = 0.0
    feedforward_bias_yaw: float = 0.0

    def __post_init__(self):
        # The base validator iterates fields(self), which would incorrectly
        # forbid signed new biases. Validate its own fields on a base instance.
        BaselineConfig(**{f.name: getattr(self, f.name) for f in fields(BaselineConfig)})
        if not isinstance(self.feedforward_enabled, bool):
            raise ValueError('feedforward_enabled must be a bool')
        for name in ('feedforward_gain_y', 'feedforward_gain_yaw'):
            value = getattr(self, name)
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(name + ' must be finite and nonnegative')
        for name in ('feedforward_bias_y', 'feedforward_bias_yaw'):
            if not math.isfinite(getattr(self, name)):
                raise ValueError(name + ' must be finite; signed values are allowed')


class TravelVelocityAdapter(BaselineAdapter):
    def __init__(self, config=None):
        super().__init__(config or AdapterConfig())

    def _reset(self, reason):
        super()._reset(reason)
        self.feedforward_delta = [0.0, 0.0]
        self.feedback_unclamped = [0.0, 0.0]
        self.total_unclamped = [0.0, 0.0]
        self.total_saturated = [False, False]

    def snapshot(self):
        with self._lock:
            result = super().snapshot()
            result.update(feedforward_delta=list(self.feedforward_delta),
                          feedback_unclamped=list(self.feedback_unclamped),
                          total_unclamped=list(self.total_unclamped),
                          total_saturated=list(self.total_saturated))
            return result

    def _update(self, desired, measured, stamp, now, travel):
        cfg = self.config
        neutral = (cfg.feedforward_gain_y == cfg.feedforward_gain_yaw == 1.0 and
                   cfg.feedforward_bias_y == cfg.feedforward_bias_yaw == 0.0)
        if not cfg.feedforward_enabled or neutral or not cfg.enabled:
            # Exact original arithmetic and branch order, not an approximate
            # reimplementation. Also retains the original disabled behavior.
            return super()._update(desired, measured, stamp, now, travel)
        return self._update_feedforward(desired, measured, stamp, now, travel)

    def _update_feedforward(self, desired, measured, stamp, now, travel):
        if len(desired) != 3 or len(measured) != 3:
            raise ValueError('desired and measured must contain vx, vy, wz')
        result = list(desired)
        cfg = self.config
        if not travel:
            self.reset('hold')
            return result
        if not all(math.isfinite(v) for v in desired):
            raise ValueError('desired velocity must be finite')
        if not all(math.isfinite(v) for v in list(measured) + [stamp, now]):
            self.reset('invalid_feedback')
            return result
        if not -0.02 <= now - stamp <= cfg.max_feedback_age:
            self.reset('stale_feedback')
            return result
        if self.last_now is not None and not 0.0 <= now - self.last_now <= cfg.max_tick_gap:
            self.reset('clock_discontinuity')
            return result
        tick_dt = 0.0 if self.last_now is None else now - self.last_now
        self.last_now = now
        if self.last_stamp is None:
            self.last_stamp = stamp
            self.travel_since = now
            self.previous_desired = list(desired[1:])
            self.reason = 'warming'
            return result
        sample_dt = stamp - self.last_stamp
        if sample_dt < -1e-9 or sample_dt > cfg.max_sample_gap:
            self.reset('sample_discontinuity')
            return result
        age = now - self.travel_since
        ramp = clip((age - cfg.warmup) / cfg.ramp, 0.0, 1.0)
        limits = (cfg.output_limit_y, cfg.output_limit_yaw)
        correction_limits = (cfg.correction_limit_y, cfg.correction_limit_yaw)
        slew = (cfg.correction_slew_y, cfg.correction_slew_yaw)
        gains = (cfg.feedforward_gain_y, cfg.feedforward_gain_yaw)
        biases = (cfg.feedforward_bias_y, cfg.feedforward_bias_yaw)
        if sample_dt > 1e-9:
            self.last_stamp = stamp
            self.feedback_updates += 1
            alpha = -math.expm1(-sample_dt / cfg.error_tau)
            for j, i in enumerate((1, 2)):
                kp = (cfg.kp_y, cfg.kp_yaw)[j]
                ki = (cfg.ki_y, cfg.ki_yaw)[j]
                deadband = (cfg.deadband_y, cfg.deadband_yaw)[j]
                error_limit = (cfg.error_limit_y, cfg.error_limit_yaw)[j]
                integral_limit = (cfg.integral_limit_y, cfg.integral_limit_yaw)[j]
                reversal_threshold = (cfg.reversal_threshold_y, cfg.reversal_threshold_yaw)[j]
                previous = self.previous_desired[j]
                if (previous * desired[i] < 0.0 and
                        min(abs(previous), abs(desired[i])) > reversal_threshold):
                    self.filtered_error[j] = self.integral[j] = 0.0
                    self.target[j] = self.correction[j] = 0.0
                self.previous_desired[j] = desired[i]

                # The desired reference is exactly the input of the original
                # P adapter (already slewed TEB target), never the amplified FF.
                raw_error = clip(desired[i] - measured[i], -error_limit, error_limit)
                self.filtered_error[j] += alpha * (raw_error - self.filtered_error[j])
                filtered = self.filtered_error[j]
                error = math.copysign(max(0.0, abs(filtered) - deadband), filtered)
                proportional = kp * error
                ff = (gains[j] - 1.0) * desired[i] + biases[j]
                self.feedforward_delta[j] = ff
                candidate = self.integral[j]
                settled = abs(self.target[j] - self.correction[j]) <= slew[j] * sample_dt + 1e-9
                # Preserve warmup/ramp/slew gating. Anti-windup additionally
                # sees actual combined FF+P/I total-output saturation, rather
                # than only the feedback correction limit.
                if ramp >= 1.0 and settled:
                    if error == 0.0:
                        candidate *= math.exp(-sample_dt / cfg.integral_release_tau)
                    else:
                        candidate = clip(candidate + ki * error * sample_dt,
                                         -integral_limit, integral_limit)
                    trial_feedback = proportional + candidate
                    bounded_feedback = clip(trial_feedback, -correction_limits[j], correction_limits[j])
                    trial_total = desired[i] + ff + bounded_feedback
                    pushes_feedback_limit = ((trial_feedback > correction_limits[j] and error > 0.0) or
                                             (trial_feedback < -correction_limits[j] and error < 0.0))
                    pushes_total_limit = ((trial_total > limits[j] and error > 0.0) or
                                          (trial_total < -limits[j] and error < 0.0))
                    if not (pushes_feedback_limit or pushes_total_limit):
                        self.integral[j] = candidate
                self.feedback_unclamped[j] = proportional + self.integral[j]
                feedback = clip(self.feedback_unclamped[j], -correction_limits[j], correction_limits[j])
                self.total_unclamped[j] = desired[i] + ff + feedback
                self.total_saturated[j] = abs(self.total_unclamped[j]) > limits[j]
                low, high = -limits[j] - desired[i], limits[j] - desired[i]
                self.target[j] = ramp * clip(ff + feedback, low, high)
        for j, i in enumerate((1, 2)):
            delta = slew[j] * tick_dt
            self.correction[j] += clip(self.target[j] - self.correction[j], -delta, delta)
            # Combined correction includes FF; correction_limit still caps the
            # P/I contribution only. This final bound covers the real SI output.
            low, high = -limits[j] - desired[i], limits[j] - desired[i]
            self.correction[j] = clip(self.correction[j], low, high)
            result[i] = desired[i] + self.correction[j]
        self.reason = 'active' if ramp >= 1.0 else 'warming'
        return result
