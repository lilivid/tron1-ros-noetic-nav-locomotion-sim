#!/usr/bin/env python3
"""Independent crossing evidence from measured simulator poses, with no ROS.

Feed actual Gazebo base and foot *contact point* world positions. Link origins
above a spherical foot's sole must first be shifted to its contact point. This
module must not feed pose or commands back into navigation or locomotion.
"""
import math
from terrain import height_at, slope_at, metadata


def _xyz(value):
    if isinstance(value, dict):
        return tuple(float(value[k]) for k in ('x', 'y', 'z'))
    return tuple(float(value[i]) for i in range(3))


class TerrainAudit:
    """Audit one +x stair crossing and one -x ramp crossing.

    ``update`` accepts [x,y,z], optional foot position sequences or a mapping
    of names to [x,y,z], and optional roll/pitch/yaw in radians. ``report``
    includes independent fall, coverage and elevated-foot-contact checks.
    Sampling should be >=20 Hz. Multiple samples on the summit are required
    to avoid accepting a transient point near the geometric boundary.
    """
    def __init__(self, contact_tolerance=.015, min_base_clearance=.40,
                 max_tilt=.80, minimum_contact_samples=3):
        self.contact_tolerance = float(contact_tolerance)
        self.minimum_base_clearance = float(min_base_clearance)
        self.allowed_tilt = float(max_tilt)
        self.minimum_contact_samples = int(minimum_contact_samples)
        self.samples = 0
        self.foot_samples = 0
        self.distance_3d = 0.0
        self.distance_xy = 0.0
        self.last_base = None
        self.first_base = None
        self.minimum_clearance = float('inf')
        self.maximum_tilt = 0.0
        self.maximum_terrain_height = 0.0
        self.maximum_slope_degrees = 0.0
        self.first_timestamp = None
        self.last_timestamp = None
        self.features = {
            'stairs': self._feature(2.0, 5.3, 0.0, 1, metadata()['stairs']['maximum_height'],
                                    [2.25, 2.75, 3.65, 4.55, 5.05]),
            'ramp': self._feature(1.5, 5.5, 3.0, -1, .20,
                                  [5.15, 4.6, 3.5, 2.4, 1.85]),
        }

    @staticmethod
    def _feature(lo, hi, y, direction, top, stations):
        return dict(x_min=lo, x_max=hi, center_y=y, direction=direction,
                    top_height=top, stations=stations, station_index=0,
                    before=False, after=False, samples=0, summit_contact_samples=0,
                    summit_contact_feet=set(), max_ground_height=0.0,
                    max_base_z=None, min_base_z=None, maximum_slope_degrees=0.0,
                    active=False, uninterrupted=True, corridor_departures=0,
                    maximum_sample_gap_xy=0.0)

    def update(self, base_position, foot_positions=None, orientation_rpy=None, timestamp=None):
        base = _xyz(base_position)
        if not all(math.isfinite(v) for v in base):
            raise ValueError('Base position must contain finite coordinates')
        x, y, z = base
        self.samples += 1
        self.first_base = self.first_base or base
        sample_gap_xy = 0.0
        if self.last_base is not None:
            delta = [a-b for a, b in zip(base, self.last_base)]
            sample_gap_xy = math.hypot(delta[0], delta[1])
            self.distance_xy += sample_gap_xy
            self.distance_3d += math.sqrt(sum(v*v for v in delta))
        self.last_base = base
        if timestamp is not None:
            if self.first_timestamp is None:
                self.first_timestamp = float(timestamp)
            self.last_timestamp = float(timestamp)
        self.minimum_clearance = min(self.minimum_clearance, z-height_at(x, y))
        self.maximum_terrain_height = max(self.maximum_terrain_height, height_at(x, y))
        self.maximum_slope_degrees = max(self.maximum_slope_degrees,
                                         abs(math.degrees(slope_at(x, y))))
        if orientation_rpy is not None:
            self.maximum_tilt = max(self.maximum_tilt, abs(float(orientation_rpy[0])),
                                    abs(float(orientation_rpy[1])))
        feet = foot_positions or {}
        if not isinstance(feet, dict):
            feet = {str(i): p for i, p in enumerate(feet)}
        feet = {name: _xyz(p) for name, p in feet.items()}
        self.foot_samples += bool(feet)
        for feature in self.features.values():
            if feature['active'] and not feature['after']:
                feature['maximum_sample_gap_xy'] = max(feature['maximum_sample_gap_xy'], sample_gap_xy)
                if sample_gap_xy > .35:
                    feature['uninterrupted'] = False
                if abs(y-feature['center_y']) > .72:
                    feature['uninterrupted'] = False
                    feature['corridor_departures'] += 1
            if abs(y-feature['center_y']) > .72:
                continue
            lo, hi, direction = feature['x_min'], feature['x_max'], feature['direction']
            if ((direction == 1 and lo-.7 <= x < lo-.05) or
                    (direction == -1 and hi+.05 < x <= hi+.7)):
                feature['before'] = True
            if not feature['before']:
                continue
            if lo <= x <= hi:
                feature['active'] = True
                feature['samples'] += 1
                ground = height_at(x, y)
                feature['max_ground_height'] = max(feature['max_ground_height'], ground)
                feature['maximum_slope_degrees'] = max(feature['maximum_slope_degrees'],
                    abs(math.degrees(slope_at(x, y))))
                feature['max_base_z'] = z if feature['max_base_z'] is None else max(z, feature['max_base_z'])
                feature['min_base_z'] = z if feature['min_base_z'] is None else min(z, feature['min_base_z'])
                index = feature['station_index']
                if index < len(feature['stations']):
                    station = feature['stations'][index]
                    # Only accept observations close to the next ordered station;
                    # a teleported pose cannot fill all intermediate stations.
                    if abs(x-station) <= .22:
                        feature['station_index'] += 1
                contact_this_sample = False
                for name, (fx, fy, fz) in feet.items():
                    if (abs(fy-feature['center_y']) <= .8 and lo <= fx <= hi and
                            abs(height_at(fx, fy)-feature['top_height']) < .005 and
                            abs(fz-height_at(fx, fy)) <= self.contact_tolerance):
                        contact_this_sample = True
                        feature['summit_contact_feet'].add(str(name))
                if contact_this_sample:
                    feature['summit_contact_samples'] += 1
            if feature['station_index'] == len(feature['stations']):
                if ((direction == 1 and hi+.05 < x <= hi+.7) or
                        (direction == -1 and lo-.7 <= x < lo-.05)):
                    feature['after'] = True

    def report(self):
        healthy = (self.samples > 0 and self.minimum_clearance >= self.minimum_base_clearance
                   and self.maximum_tilt <= self.allowed_tilt)
        features = {}
        for name, original in self.features.items():
            feature = dict(original)
            feature['summit_contact_feet'] = sorted(original['summit_contact_feet'])
            feature['ordered_stations_observed'] = feature.pop('station_index')
            feature['crossed'] = (feature['before'] and feature['after'] and feature['uninterrupted'] and
                feature['ordered_stations_observed'] == len(feature['stations']))
            feature['elevated_contact_confirmed'] = (
                feature['summit_contact_samples'] >= self.minimum_contact_samples)
            feature['passed'] = feature['crossed'] and feature['elevated_contact_confirmed'] and healthy
            features[name] = feature
        return dict(
            passed=healthy and all(f['passed'] for f in features.values()),
            no_fall_observed=healthy, samples=self.samples, samples_with_feet=self.foot_samples,
            distance_xy=self.distance_xy, distance_3d=self.distance_3d,
            minimum_base_clearance=None if not self.samples else self.minimum_clearance,
            maximum_abs_roll_pitch=self.maximum_tilt,
            maximum_terrain_height=self.maximum_terrain_height,
            maximum_slope_degrees=self.maximum_slope_degrees,
            elapsed_seconds=(None if self.first_timestamp is None else self.last_timestamp-self.first_timestamp),
            first_base=self.first_base, last_base=self.last_base,
            criteria=dict(minimum_base_clearance=self.minimum_base_clearance,
                          maximum_abs_roll_pitch=self.allowed_tilt,
                          foot_contact_height_tolerance=self.contact_tolerance,
                          maximum_continuous_sample_gap_xy=.35,
                          crossing_centerline_halfwidth=.72,
                          minimum_summit_contact_samples=self.minimum_contact_samples),
            features=features, terrain=metadata(),
            interpretation='Actual-pose terrain-crossing evidence; independent of navigation success. '
                           'Combine with navigation action results and continuous trajectory logs. '
                           'Geometric foot proximity is not a measured contact-force signal.')
