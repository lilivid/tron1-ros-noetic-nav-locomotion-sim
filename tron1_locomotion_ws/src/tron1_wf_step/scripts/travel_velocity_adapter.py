#!/usr/bin/env python3
"""Optional SI-unit feedback outside the unchanged official PF policy.

This module has no ROS or Gazebo dependencies.  It adjusts only travel vy/wz;
the caller continues to own hold, watchdog, emergency stop and Gym scaling.
"""
import math
import threading
from dataclasses import dataclass, fields


def clip(value, low, high):
    return max(low, min(high, value))


@dataclass
class AdapterConfig:
    enabled: bool = False
    error_tau: float = 0.65
    max_feedback_age: float = 0.30
    max_sample_gap: float = 0.25
    max_tick_gap: float = 0.25
    warmup: float = 0.40
    ramp: float = 0.80
    integral_release_tau: float = 3.0
    kp_y: float = 0.60
    kp_yaw: float = 0.40
    ki_y: float = 0.08
    ki_yaw: float = 0.06
    deadband_y: float = 0.008
    deadband_yaw: float = 0.015
    error_limit_y: float = 0.35
    error_limit_yaw: float = 0.80
    correction_limit_y: float = 0.06
    correction_limit_yaw: float = 0.10
    integral_limit_y: float = 0.035
    integral_limit_yaw: float = 0.06
    correction_slew_y: float = 0.04
    correction_slew_yaw: float = 0.08
    output_limit_y: float = 0.16
    output_limit_yaw: float = 0.35
    reversal_threshold_y: float = 0.02
    reversal_threshold_yaw: float = 0.04

    def __post_init__(self):
        if not isinstance(self.enabled, bool):
            raise ValueError('enabled must be a bool')
        for field in fields(self):
            if field.name == 'enabled':
                continue
            value = getattr(self, field.name)
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(field.name + ' must be finite and nonnegative')
        for name in ('error_tau', 'max_feedback_age', 'max_sample_gap',
                     'max_tick_gap', 'ramp', 'integral_release_tau',
                     'correction_slew_y', 'correction_slew_yaw',
                     'output_limit_y', 'output_limit_yaw'):
            if getattr(self, name) <= 0.0:
                raise ValueError(name + ' must be positive')


class TravelVelocityAdapter:
    def __init__(self, config=None):
        self.config = config or AdapterConfig()
        self._lock = threading.RLock()
        self.reset('initial')

    def reset(self, reason='reset'):
        with self._lock:
            self._reset(reason)

    def _reset(self, reason):
        self.reason = reason
        self.last_now = None
        self.last_stamp = None
        self.travel_since = None
        self.filtered_error = [0.0, 0.0]
        self.integral = [0.0, 0.0]
        self.correction = [0.0, 0.0]
        self.target = [0.0, 0.0]
        self.previous_desired = [0.0, 0.0]
        self.feedback_updates = 0

    def snapshot(self):
        with self._lock:
            return dict(reason=self.reason, filtered_error=list(self.filtered_error),
                        integral=list(self.integral), correction=list(self.correction),
                        target=list(self.target), feedback_updates=self.feedback_updates,
                        last_stamp=self.last_stamp)

    def update(self, desired, measured, stamp, now, travel=True):
        """Return [vx, vy, wz] in m/s, m/s, rad/s.

        `measured` must be the existing LIO body velocity filtered at tau=.25 s.
        The estimator and integrator advance once per NEW measurement stamp;
        correction slew runs at the caller's control rate.  An unavailable or
        old measurement drops the optional correction; the caller's existing
        watchdog is responsible for stopping the robot.
        """
        with self._lock:
            return self._update(desired, measured, stamp, now, travel)

    def _update(self, desired, measured, stamp, now, travel):
        if len(desired) != 3 or len(measured) != 3:
            raise ValueError('desired and measured must contain vx, vy, wz')
        result = list(desired)
        cfg = self.config
        if not cfg.enabled or not travel:
            self.reset('disabled' if not cfg.enabled else 'hold')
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
                raw_error = clip(desired[i] - measured[i], -error_limit, error_limit)
                self.filtered_error[j] += alpha * (raw_error - self.filtered_error[j])
                filtered = self.filtered_error[j]
                error = math.copysign(max(0.0, abs(filtered) - deadband), filtered)
                low = max(-correction_limits[j], -limits[j] - desired[i])
                high = min(correction_limits[j], limits[j] - desired[i])
                proportional = kp * error
                candidate = self.integral[j]
                # Do not integrate during warmup, ramp, or a slew-limited catch-up.
                settled = abs(self.target[j] - self.correction[j]) <= slew[j] * sample_dt + 1e-9
                if ramp >= 1.0 and settled:
                    if error == 0.0:
                        candidate *= math.exp(-sample_dt / cfg.integral_release_tau)
                    else:
                        candidate = clip(candidate + ki * error * sample_dt,
                                         -integral_limit, integral_limit)
                    trial = proportional + candidate
                    if not ((trial > high and error > 0.0) or
                            (trial < low and error < 0.0)):
                        self.integral[j] = candidate
                self.target[j] = ramp * clip(proportional + self.integral[j], low, high)
        for j, i in enumerate((1, 2)):
            delta = slew[j] * tick_dt
            self.correction[j] += clip(self.target[j] - self.correction[j], -delta, delta)
            low = max(-correction_limits[j], -limits[j] - desired[i])
            high = min(correction_limits[j], limits[j] - desired[i])
            self.correction[j] = clip(self.correction[j], low, high)
            result[i] = desired[i] + self.correction[j]
        self.reason = 'active' if ramp >= 1.0 else 'warming'
        return result
