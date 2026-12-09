"""One current-run, sensor-derived fixed XY origin shift; raw LIO is untouched."""
import math

MODE = 'fixed_ground_projection_v1'


def validate_contract(value, now, started_at):
    if not isinstance(value, dict) or value.get('mode') != MODE:
        raise ValueError('origin contract mode')
    if value.get('frame') != 'camera_init' or not value.get('contract_id'):
        raise ValueError('origin frame or identity')
    digest = value.get('source_sha256', '')
    if len(digest) != 64 or any(c not in '0123456789abcdef' for c in digest):
        raise ValueError('origin source digest')
    plane = [float(x) for x in value['plane']]
    offset = [float(x) for x in value['offset_xy']]
    height = float(value['initial_lidar_clearance'])
    created = float(value['created_at_sim'])
    source = float(value['source_stamp'])
    if len(plane) != 3 or len(offset) != 2 or not all(math.isfinite(x) for x in plane+offset+[height, created, source]):
        raise ValueError('nonfinite origin geometry')
    if not .3 < height < 2.0 or not started_at-.5 <= created <= now+.1 or not 0 <= now-created < 5:
        raise ValueError('origin outside current run')
    if not 0 <= created-source <= 5:
        raise ValueError('stale calibration source')
    a, b, _ = plane
    expected = [-a*height/(1+a*a+b*b), -b*height/(1+a*a+b*b)]
    if max(abs(x-y) for x,y in zip(offset, expected)) > 1e-7:
        raise ValueError('origin offset disagrees with measured plane')
    return dict(value, offset_xy=offset)


class LockedProjection:
    def __init__(self, rospy, enabled):
        self.ros = rospy
        self.enabled = enabled
        self.started_at = rospy.get_time()
        self.contract = None
        self.next_poll = -1.
        self.ready_published = False
        self.invalidated = False

    def try_lock(self):
        if not self.enabled:
            return True
        if self.invalidated:
            return False
        now = self.ros.get_time()
        if now < self.next_poll:
            return self.contract is not None
        self.next_poll = now+(.5 if self.contract is not None else .2)
        value = self.ros.get_param('/wf_step/navigation_origin', None)
        if self.contract is not None:
            keys = ('mode','contract_id','offset_xy','source_sha256','plane','initial_lidar_clearance')
            if not isinstance(value,dict) or any(value.get(k) != self.contract[k] for k in keys):
                self.invalidated = True
                self.ros.set_param('/wf_step/navigation_origin_ready', dict(ready=False, reason='locked_origin_changed'))
                self.ros.logerr('Locked navigation origin changed; bridge stop latched')
                return False
            return True
        if value is None:
            return False
        try:
            self.contract = validate_contract(value, now, self.started_at)
        except (KeyError, TypeError, ValueError) as error:
            self.ros.logwarn_throttle(2., 'Navigation origin not ready: %s', str(error))
            return False
        return True

    def transform_xy(self, x, y):
        if not self.enabled:
            return x,y
        if self.contract is None:
            raise RuntimeError('navigation origin not locked')
        d = self.contract['offset_xy']
        return x-d[0],y-d[1]

    def published(self, stamp):
        if self.enabled and not self.ready_published:
            value = {key:self.contract[key] for key in ('mode','contract_id','offset_xy','source_sha256')}
            value.update(ready=True, first_odom_stamp=stamp)
            self.ros.set_param('/wf_step/navigation_origin_ready', value)
            self.ready_published = True
