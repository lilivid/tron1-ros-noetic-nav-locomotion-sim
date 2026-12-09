#!/usr/bin/env python3
"""Independent WF terrain map with an explicit static-survey freeze.

Build the static map without pedestrians first. After the surveyed route is
covered, call /terrain_mapper/freeze_map (std_srvs/SetBool, data: true).
Frozen mode retains the surveyed map and floor, while current lidar returns
still produce live obstacle points. This is reactive obstacle observation, not
pedestrian tracking or semantic classification. It consumes no Gazebo truth.
"""
import json
import math
import threading
import time

import numpy as np
from terrain_mapper_base import DEFAULTS, TerrainGrid, cloud_xyz


def planning_occupancy(occupancy):
    """Planning constraint, not a second measurement of an unseen obstacle.

    ROS 1 ObstacleLayer can replace NO_INFORMATION with cleared FREE_SPACE.
    Map unknown to a conservative lethal planning boundary, while publishing
    the original occupancy map separately with its honest -1 unknown values.
    """
    return np.where(occupancy < 0, 100, occupancy).astype(np.int8)


class FreezableTerrainGrid(TerrainGrid):
    def __init__(self, **parameters):
        super().__init__(**parameters)
        self.frozen = False
        self.latest_occupancy = None
        self.freeze_stamp = None

    def set_frozen(self, enabled, stamp=None):
        if enabled and self.latest_occupancy is None:
            return False, 'Map is not calibrated yet; survey the static scene first.'
        self.frozen = bool(enabled)
        self.freeze_stamp = stamp if enabled else None
        return True, ('Static map/floor frozen; current obstacle returns remain live.' if enabled else
                      'Static survey resumed. Remove pedestrians before updating the reference map.')

    def process(self, points, lidar_pose, stamp):
        if not self.frozen:
            result = super().process(points, lidar_pose, stamp)
            if result is not None:
                self.latest_occupancy = result[0].copy()
            self.last_status.update(static_map_frozen=False,
                                    dynamic_observation_mode=False,
                                    dynamic_test_requirement='Survey without pedestrians, then freeze_map=true.')
            return result
        start = time.monotonic()
        points = np.asarray(points, np.float32).reshape((-1, 3))
        pose = np.asarray(lidar_pose, float).reshape(3)
        points = points[np.isfinite(points).all(axis=1)]
        cap = int(self.p['maximum_points'])
        if len(points) > cap:
            points = points[::int(math.ceil(len(points)/cap))]
        radius = np.linalg.norm(points[:, :2]-pose[:2], axis=1)
        points = points[(radius >= self.p['self_radius']) & (radius <= self.p['maximum_range'])]
        ix, iy, valid = self._indices(points)
        points, ix, iy = points[valid], ix[valid], iy[valid]
        z = points[:, 2]-self.ground_plane[0]*points[:, 0]-self.ground_plane[1]*points[:, 1]
        reference = self.floor[iy, ix]
        # Unknown reference terrain is conservative: use the original floor,
        # never invent an elevated support or erase unknown static cells.
        reference = np.where(np.isfinite(reference), reference, self.ground_z)
        height = z-reference
        obstacle = ((height > self.p['obstacle_min_height']) &
                    (height <= self.p['obstacle_max_height']))
        self.processed_scans += 1
        self.last_status.update(
            ready=True, static_map_frozen=True, dynamic_observation_mode=True,
            freeze_stamp=self.freeze_stamp, processed_scans=self.processed_scans,
            retained_points=len(points), obstacle_points=int(np.count_nonzero(obstacle)),
            processing_ms=round((time.monotonic()-start)*1000, 2),
            live_obstacle_source='Current cloud_registered relative to frozen surveyed floor',
            truth_input=False)
        if self.p['debug_npz_path'] and (self.last_debug_stamp is None or
                stamp-self.last_debug_stamp >= self.p['debug_interval']):
            self.save_debug(self.p['debug_npz_path'], points, pose, stamp, self.latest_occupancy)
            self.last_debug_stamp = stamp
        return self.latest_occupancy.copy(), points[obstacle]


def main():
    import rospy
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs import point_cloud2
    from std_msgs.msg import Header, String
    from std_srvs.srv import SetBool, SetBoolResponse

    rospy.init_node('terrain_mapper')
    parameters = {key: rospy.get_param('~'+key, value) for key, value in DEFAULTS.items()}
    mapper = FreezableTerrainGrid(**parameters)
    frame = rospy.get_param('~frame_id', 'camera_init').lstrip('/')
    # One lock serializes map updates and freezing. Subscriber callbacks only
    # replace pointers; no mapping data can change midway through a freeze.
    lock = threading.RLock()
    state = dict(cloud=None, odometry=None, last_stamp=None)
    map_pub = rospy.Publisher('/traversability_map', OccupancyGrid, queue_size=1, latch=True)
    planning_pub = rospy.Publisher('/navigation_reference_map', OccupancyGrid, queue_size=1, latch=True)
    obstacle_pub = rospy.Publisher('/terrain_obstacles', PointCloud2, queue_size=1)
    status_pub = rospy.Publisher('/terrain_mapper/status', String, queue_size=1, latch=True)

    def cloud_received(message):
        with lock:
            state['cloud'] = message

    def odometry_received(message):
        with lock:
            state['odometry'] = message

    def freeze(request):
        with lock:
            success, message = mapper.set_frozen(request.data, rospy.get_time())
        return SetBoolResponse(success=success, message=message)

    def update(_event):
        with lock:
            cloud, odometry = state['cloud'], state['odometry']
            if cloud is None or odometry is None:
                return
            if cloud.header.frame_id.lstrip('/') != frame or odometry.header.frame_id.lstrip('/') != frame:
                rospy.logwarn_throttle(5, 'terrain_mapper requires both inputs in '+frame)
                return
            stamp = cloud.header.stamp.to_sec()
            if stamp == state['last_stamp']:
                return
            # Use recent measured odometry; stale data must not calibrate or
            # classify a new scan around a distant, outdated robot position.
            if abs(stamp-odometry.header.stamp.to_sec()) > .5:
                rospy.logwarn_throttle(5, 'terrain_mapper cloud/odometry time difference exceeds .5 s')
                return
            state['last_stamp'] = stamp
            p = odometry.pose.pose.position
            try:
                result = mapper.process(cloud_xyz(cloud), (p.x, p.y, p.z), stamp)
            except (ValueError, KeyError, TypeError, OSError) as error:
                rospy.logerr_throttle(5, 'terrain_mapper rejected input: '+str(error))
                return
            status_pub.publish(String(data=json.dumps(mapper.last_status)))
            if result is None:
                return
            occupancy, obstacles = result
            grid = OccupancyGrid()
            grid.header = Header(stamp=cloud.header.stamp, frame_id=frame)
            grid.info.map_load_time = rospy.Time.now()
            grid.info.resolution = mapper.resolution
            grid.info.width, grid.info.height = mapper.width, mapper.height
            grid.info.origin.position.x = parameters['origin_x']
            grid.info.origin.position.y = parameters['origin_y']
            grid.info.origin.orientation.w = 1.
            grid.data = occupancy.ravel().tolist()
            map_pub.publish(grid)
            grid.data = planning_occupancy(occupancy).ravel().tolist()
            planning_pub.publish(grid)
            obstacle_pub.publish(point_cloud2.create_cloud_xyz32(grid.header, obstacles.tolist()))

    rospy.Subscriber('/cloud_registered', PointCloud2, cloud_received, queue_size=1, buff_size=2**24)
    rospy.Subscriber('/Odometry', Odometry, odometry_received, queue_size=5)
    rospy.Service('~freeze_map', SetBool, freeze)
    rospy.Timer(rospy.Duration(1./float(parameters['update_rate'])), update)
    rospy.loginfo('WF mapper: static survey first; freeze_map=true before introducing pedestrians.')
    rospy.spin()


if __name__ == '__main__':
    main()
