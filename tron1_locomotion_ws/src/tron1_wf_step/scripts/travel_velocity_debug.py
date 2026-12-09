#!/usr/bin/env python3
"""Optional diagnostics only. This module supplies no values to control."""
import json
import math
from dataclasses import asdict


def json_finite(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: json_finite(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_finite(item) for item in value]
    return value


class TravelDebugPublisher:
    def __init__(self, ros, string_type, adapter):
        self.ros = ros
        self.string_type = string_type
        self.adapter = adapter
        self.last_stamp = None
        self.enabled = bool(ros.get_param('~travel_feedback_debug_enabled', True))
        frequency = float(ros.get_param('~travel_feedback_debug_rate', 5.0))
        if not math.isfinite(frequency) or frequency <= 0.0:
            frequency = 5.0
        self.period = 1.0 / min(5.0, frequency)
        self.publisher = ros.Publisher('/wf_step/travel_feedback_debug', string_type, queue_size=5) if self.enabled else None
        self.config = asdict(adapter.config)

    def emit(self, now, source_stamp, desired, measured, policy_command, mode):
        # All paths are diagnostic only, including failure and clock rewind.
        # Publishing occurs after the corresponding control command publication.
        if not self.enabled:
            return
        try:
            if self.last_stamp is not None and 0.0 <= now - self.last_stamp < self.period - 1e-9:
                return
            self.last_stamp = now
            command = [policy_command.linear.x, policy_command.linear.y,
                       policy_command.angular.z]
            applied = [command[0] * 1.5 / 2.0, command[1] / 2.0,
                       command[2] * 0.5 / 0.25]
            record = dict(schema_version=1, stamp=now, source_stamp=source_stamp,
                          source_age=now-source_stamp if source_stamp >= 0.0 else None,
                          desired=list(desired), measured=list(measured), applied=applied,
                          policy_command=command, mode=mode,
                          units=dict(desired='[m/s,m/s,rad/s]', measured='[m/s,m/s,rad/s]',
                                     applied='[m/s,m/s,rad/s]', policy_command='/policy/cmd_vel before official user_cmdscale'),
                          adapter=dict(snapshot=self.adapter.snapshot(), config=self.config),
                          ground_truth_input=False)
            self.publisher.publish(self.string_type(data=json.dumps(json_finite(record),
                                        ensure_ascii=True, allow_nan=False, separators=(',', ':'))))
        except Exception as error:
            # A recorder/transport fault must not modify or interrupt control.
            try:
                self.ros.logwarn_throttle(5.0, 'travel feedback debug unavailable: %s', str(error))
            except Exception:
                pass
