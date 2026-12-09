"""Pure, source-stamped body-z gyro filter for optional stationary damping.

This quantity is angular velocity about the IMU/body z axis, in rad/s. It is
not an Euler yaw derivative in camera_init. No pose, quaternion, simulator
truth, ROS, publication, locking, or emergency-stop behavior is implemented.
The caller owns those policies and must act on ``status()['ready']``.
"""
import math
from numbers import Integral, Real


class BodyYawRate:
    MAX_AGE_NS = 100_000_000
    FUTURE_TOLERANCE_NS = 20_000_000
    REINITIALIZE_GAP_NS = 100_000_000

    def __init__(self, tau=.02):
        if isinstance(tau, bool) or not isinstance(tau, Real):
            raise ValueError('tau must be a positive finite number of seconds')
        try:
            tau = float(tau)
        except (OverflowError, ValueError):
            raise ValueError('tau must be a positive finite number of seconds')
        if not math.isfinite(tau) or tau <= 0.:
            raise ValueError('tau must be a positive finite number of seconds')
        self.tau = tau
        self.source_stamp_ns = None
        self.raw = None
        self.filtered = None
        # received counts valid, non-regressing messages, including duplicates.
        # Only a strictly new source stamp advances updates and clears a fault.
        self.received = 0
        self.updates = 0
        self.duplicates = 0
        self.invalid_received = 0
        self.reinitializations = 0
        self._fault = None

    @staticmethod
    def _valid_ns(value):
        # Reject float conversions: nanoseconds must remain exact integers.
        return isinstance(value, Integral) and not isinstance(value, bool) and value >= 0

    def _reject(self, reason):
        self.invalid_received += 1
        self._fault = reason
        return False

    def update(self, stamp_ns, gyro_z, frame_id='body'):
        """Accept one message; return False for invalid/regressing input.

        Duplicates return True and are counted, but neither refilter nor clear
        an existing fault. Invalid input keeps the last accepted source/rates
        available for audit. A strictly newer valid sample clears that fault.
        """
        if not self._valid_ns(stamp_ns):
            return self._reject('invalid_stamp_ns')
        stamp_ns = int(stamp_ns)
        if frame_id != 'body':
            return self._reject('invalid_frame')
        if isinstance(gyro_z, bool) or not isinstance(gyro_z, Real):
            return self._reject('invalid_gyro_z')
        try:
            gyro_z = float(gyro_z)
        except (OverflowError, ValueError):
            return self._reject('invalid_gyro_z')
        if not math.isfinite(gyro_z):
            return self._reject('invalid_gyro_z')
        if self.source_stamp_ns is not None and stamp_ns < self.source_stamp_ns:
            return self._reject('source_time_reversed')
        self.received += 1
        if stamp_ns == self.source_stamp_ns:
            self.duplicates += 1
            return True
        gap = None if self.source_stamp_ns is None else stamp_ns - self.source_stamp_ns
        if gap is None or gap > self.REINITIALIZE_GAP_NS:
            self.filtered = gyro_z
            if gap is not None:
                self.reinitializations += 1
        else:
            alpha = -math.expm1(-(gap / 1e9) / self.tau)
            self.filtered = (1. - alpha) * self.filtered + alpha * gyro_z
        self.source_stamp_ns = stamp_ns
        self.raw = gyro_z
        self.updates += 1
        self._fault = None
        return True

    def status(self, now_ns):
        """Report freshness with inclusive [-20 ms, +100 ms] integer bounds."""
        valid_now = self._valid_ns(now_ns)
        age = (int(now_ns) - self.source_stamp_ns
               if valid_now and self.source_stamp_ns is not None else None)
        if not valid_now:
            reason = 'invalid_now_ns'
        elif self._fault is not None:
            reason = self._fault
        elif self.source_stamp_ns is None:
            reason = 'missing'
        elif age < -self.FUTURE_TOLERANCE_NS:
            reason = 'source_in_future'
        elif age > self.MAX_AGE_NS:
            reason = 'source_stale'
        else:
            reason = 'ok'
        return dict(ready=reason == 'ok', reason=reason,
                    source_stamp_ns=self.source_stamp_ns, age_ns=age,
                    raw=self.raw, filtered=self.filtered,
                    received=self.received, updates=self.updates,
                    duplicates=self.duplicates,
                    invalid_received=self.invalid_received,
                    reinitializations=self.reinitializations, tau=self.tau,
                    frame_id='body', quantity='body_z_angular_velocity_rad_s')
