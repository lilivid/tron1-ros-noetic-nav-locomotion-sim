#!/usr/bin/env python3
"""Pure bounded data-freshness gate; no ROS, geometry, or motor operations.

The caller supplies a source stamp only after all fresh-state geometry checks
have passed. A transient hold never changes timestamps or synthesizes samples.
"""
import math


class FreshnessGate:
    def __init__(self, enabled=False, max_hold=.75, max_age=.75,
                 recovery_samples=3, recovery_span=.2):
        self.enabled = bool(enabled)
        self.max_hold, self.max_age = float(max_hold), float(max_age)
        self.required_samples, self.required_span = int(recovery_samples), float(recovery_span)
        if (not all(math.isfinite(v) and v > 0 for v in
                    (self.max_hold, self.max_age, self.required_span))
                or self.required_samples < 3):
            raise ValueError('invalid_freshness_gate_configuration')
        self.motion_hold = False
        self.holding_since = self.recovered_at = None
        self.hold_reason = self.fault = None
        self.recovery_count = 0
        self.first_recovery_stamp = self.last_recovery_stamp = None
        self.last_now = None
        self.last_hold_elapsed = 0.

    def status(self, now):
        elapsed = max(0., now-self.holding_since) if self.motion_hold else 0.
        span = (self.last_recovery_stamp-self.first_recovery_stamp
                if self.first_recovery_stamp is not None else 0.)
        return dict(motion_hold=self.motion_hold, hold_elapsed=elapsed,
                    holding_since=self.holding_since, hold_reason=self.hold_reason,
                    recovery_count=self.recovery_count, recovery_span=span,
                    recovered_at=self.recovered_at, last_hold_elapsed=self.last_hold_elapsed,
                    freshness_fault=self.fault)

    def update(self, now, source_stamp=None, transient_reason=None, source_ages=()):
        if self.fault:
            return self.status(now)
        if not math.isfinite(now) or (self.last_now is not None and now < self.last_now-1e-9):
            self.fault = 'freshness_clock_invalid_or_reversed'
            return self.status(now)
        self.last_now = now
        if not self.enabled:
            self.fault = transient_reason
            return self.status(now)
        if any(not math.isfinite(a) for a in source_ages):
            self.fault = 'invalid_source_age'
            return self.status(now)
        if any(a > self.max_age for a in source_ages):
            self.fault = 'source_age_exceeded_hard_limit'
            return self.status(now)
        if transient_reason and not self.motion_hold:
            self.motion_hold = True
            self.holding_since = now
            self.hold_reason = transient_reason
            self.recovered_at = None
            self.recovery_count = 0
            self.first_recovery_stamp = self.last_recovery_stamp = None
        if not self.motion_hold:
            return self.status(now)
        if now-self.holding_since > self.max_hold:
            self.fault = 'transient_hold_timeout'
            return self.status(now)
        if transient_reason:
            # Fresh recovery evidence must not straddle another invalid tick.
            self.recovery_count = 0
            self.first_recovery_stamp = self.last_recovery_stamp = None
            return self.status(now)
        if source_stamp is None or not math.isfinite(source_stamp):
            self.fault = 'invalid_fresh_recovery_source'
            return self.status(now)
        if self.last_recovery_stamp is not None and source_stamp < self.last_recovery_stamp-1e-9:
            self.fault = 'recovery_source_reversed'
            return self.status(now)
        if self.last_recovery_stamp is None or source_stamp > self.last_recovery_stamp+1e-9:
            if self.first_recovery_stamp is None:
                self.first_recovery_stamp = source_stamp
            self.last_recovery_stamp = source_stamp
            self.recovery_count += 1
        if (self.recovery_count >= self.required_samples
                and self.last_recovery_stamp-self.first_recovery_stamp >= self.required_span-1e-9):
            self.motion_hold = False
            self.recovered_at = now
            self.last_hold_elapsed = now-self.holding_since
        return self.status(now)
