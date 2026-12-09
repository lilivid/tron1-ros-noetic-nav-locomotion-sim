#!/usr/bin/env python3
"""Low-obstacle demonstration traversability from LIO points and odometry only.

ROS inputs: /cloud_registered and /Odometry, both in camera_init.
ROS outputs: /traversability_map, /terrain_obstacles, /terrain_mapper/status.
This is a bounded-height demonstration mapper, not general terrain semantics:
it permits terrain <= 0.28 m above the initial floor with a 3.5 cm local step
threshold (plus the distance-scaled slope allowance). The actual acceptance
stairs have 2 cm risers and a 6 cm summit; the ramp rises 20 cm at 7.125 degrees.
It does not detect negative obstacles or prove that arbitrary low objects are
load-bearing. Confirmed vertical walls persist in this static environment;
terrain edges and unconfirmed height anomalies recover with new observations.
Per-cell recent robust statistics replace lifetime point extrema. It never reads
Gazebo truth, terrain geometry, precomputed world maps, or actuator state.

Ground calibration requires a stationary start on the lowest flat floor. The
first scans robustly fit z=a*x+b*y+c to floor returns using RANSAC, rejecting
wall normals and raised terrain outliers. Height statistics use z-a*x-b*y,
so a tilted LIO coordinate frame does not turn a flat floor into an obstacle.
The calibration is fixed after acceptance; obstacle output keeps original XYZ.
Grid extrema identify floor/walls; neighbourhood discontinuities reject sharp
edges. Visibility rays fill sparse floor sampling, stopping at occupied cells.
Only the small disk under the measured LIO trajectory is also marked observed
free, addressing the lidar's close-ground blind zone without a true pose input.
"""
import json
import math
import threading
import time
import os
import numpy as np


DEFAULTS = dict(
    resolution=.20, origin_x=-10.0, origin_y=-10.0, size_x=30.0, size_y=24.0,
    update_rate=3.0, maximum_range=16.0, self_radius=.55,
    calibration_duration=1.5, calibration_scans=5,
    calibration_radius=6.0, calibration_below_lidar=.35,
    calibration_plane_iterations=120, calibration_plane_tolerance=.012,
    calibration_plane_max_tilt=.30, calibration_plane_min_inlier_ratio=.35,
    calibration_points_per_scan=1800, calibration_max_points=9000,
    calibration_min_points=100, max_terrain_height=.28, minimum_floor_offset=-.16,
    maximum_step=.035, maximum_slope=.25, obstacle_min_height=.25,
    obstacle_max_height=1.8, passed_disk_radius=.42, ray_bins=720,
    neighbour_fill_cells=2, maximum_points=40000,
    height_history_scans=5, height_trim_fraction=.20,
    persistent_wall_observations=3, persistent_wall_min_points=3,
    debug_npz_path='', debug_interval=5.0,
)


def _shift(array, dy, dx, fill):
    """out[y,x] = array[y+dy,x+dx], without wraparound."""
    out = np.full(array.shape, fill, dtype=array.dtype)
    h, w = array.shape
    y0, y1, x0, x1 = max(0, -dy), min(h, h-dy), max(0, -dx), min(w, w-dx)
    out[y0:y1, x0:x1] = array[y0+dy:y1+dy, x0+dx:x1+dx]
    return out


class TerrainGrid:
    """ROS-independent calculation core, for synthetic logic checks/replay."""
    def __init__(self, **parameters):
        self.p = dict(DEFAULTS)
        self.p.update(parameters)
        self.resolution = float(self.p['resolution'])
        self.width = int(math.ceil(self.p['size_x']/self.resolution))
        self.height = int(math.ceil(self.p['size_y']/self.resolution))
        shape = (self.height, self.width)
        self.low = np.full(shape, np.inf, np.float32)
        self.high = np.full(shape, -np.inf, np.float32)
        self.count = np.zeros(shape, np.uint32)
        self.visible_free = np.zeros(shape, bool)
        self.occupied = np.zeros(shape, bool)
        self.persistent_walls = np.zeros(shape, bool)
        self.wall_votes = np.zeros(shape, np.uint8)
        self.edge_hazard = np.zeros(shape, bool)
        self.vertical_obstacle = np.zeros(shape, bool)
        self.above_limit = np.zeros(shape, bool)
        history_shape = (int(self.p['height_history_scans']), self.height*self.width)
        self.low_history = np.full(history_shape, np.nan, np.float32)
        self.high_history = np.full(history_shape, np.nan, np.float32)
        self.history_cursor = np.zeros(self.height*self.width, np.uint16)
        self.last_updated = np.full(shape, np.nan, np.float64)
        self.frame_low = np.full(shape, np.nan, np.float32)
        self.frame_high = np.full(shape, np.nan, np.float32)
        self.frame_count = np.zeros(shape, np.int32)
        self.floor = np.full(shape, np.nan, np.float32)
        self.ground_z = None
        self.ground_plane = None
        self.plane_fit = {}
        self.initial_lidar_clearance = None
        self.calibration_values = []
        self.calibration_start = None
        self.processed_scans = 0
        self.last_status = {}
        self.last_debug_stamp = None

    def _indices(self, points):
        ix = np.floor((points[:, 0]-self.p['origin_x'])/self.resolution).astype(np.int32)
        iy = np.floor((points[:, 1]-self.p['origin_y'])/self.resolution).astype(np.int32)
        valid = (ix >= 0) & (ix < self.width) & (iy >= 0) & (iy < self.height)
        return ix, iy, valid

    def _calibrate(self, points, pose, stamp):
        r = np.linalg.norm(points[:, :2]-pose[:2], axis=1)
        candidate = points[(r > self.p['self_radius']) &
                           (r < self.p['calibration_radius']) &
                           (points[:, 2] < pose[2]-self.p['calibration_below_lidar'])]
        if len(candidate) < self.p['calibration_min_points']:
            return False
        if self.calibration_start is None:
            self.calibration_start = stamp
        stride = max(1, int(math.ceil(len(candidate)/self.p['calibration_points_per_scan'])))
        self.calibration_values.append(candidate[::stride].copy())
        # Keep recent observations bounded if the initial fit is rejected.
        self.calibration_values = self.calibration_values[-12:]
        if (len(self.calibration_values) < self.p['calibration_scans'] or
                stamp-self.calibration_start < self.p['calibration_duration']):
            return False
        combined = np.concatenate(self.calibration_values, axis=0).astype(np.float64)
        rng = np.random.RandomState(104729)
        cap = int(self.p['calibration_max_points'])
        if len(combined) > cap:
            combined = combined[rng.choice(len(combined), cap, replace=False)]
        tolerance = float(self.p['calibration_plane_tolerance'])
        tangent_limit = math.tan(float(self.p['calibration_plane_max_tilt']))
        best = None
        best_count = 0
        # RANSAC hypotheses use planes with a near-vertical normal. Vertical
        # walls are excluded geometrically, not by map/world knowledge.
        for _ in range(int(self.p['calibration_plane_iterations'])):
            selected = combined[rng.choice(len(combined), 3, replace=False)]
            normal = np.cross(selected[1]-selected[0], selected[2]-selected[0])
            if abs(normal[2]) < 1e-8:
                continue
            a, b = -normal[0]/normal[2], -normal[1]/normal[2]
            if math.hypot(a, b) > tangent_limit:
                continue
            c = selected[0, 2]-a*selected[0, 0]-b*selected[0, 1]
            clearance = pose[2]-(a*pose[0]+b*pose[1]+c)
            if not self.p['calibration_below_lidar'] < clearance < 1.8:
                continue
            residual = np.abs(combined[:, 2]-a*combined[:, 0]-b*combined[:, 1]-c)
            inliers = residual < tolerance*math.sqrt(1+a*a+b*b)
            count = int(np.count_nonzero(inliers))
            if count > best_count:
                best_count, best = count, inliers
        if best is None:
            self.plane_fit = dict(accepted=False, reason='no near-horizontal floor plane')
            return False
        # Refine only the coherent floor support, never the entire point cloud.
        design = np.column_stack((combined[:, :2], np.ones(len(combined))))
        inliers = best
        for _ in range(3):
            coefficients = np.linalg.lstsq(design[inliers], combined[inliers, 2], rcond=None)[0]
            residual = combined[:, 2]-(design[:, 0]*coefficients[0]+
                        design[:, 1]*coefficients[1]+coefficients[2])
            inliers = np.abs(residual) < tolerance*math.sqrt(1+coefficients[0]**2+coefficients[1]**2)
            if np.count_nonzero(inliers) < 3:
                self.plane_fit = dict(accepted=False, reason='plane refinement lost support')
                return False
        ratio = float(np.mean(inliers))
        tilt = math.atan(math.hypot(coefficients[0], coefficients[1]))
        rms = float(np.sqrt(np.mean(residual[inliers]**2)))
        spread = np.linalg.eigvalsh(np.cov(combined[inliers, :2].T))
        accepted = (ratio >= self.p['calibration_plane_min_inlier_ratio'] and
                    tilt <= self.p['calibration_plane_max_tilt'] and
                    spread[0] >= .10 and rms <= tolerance)
        self.plane_fit = dict(accepted=bool(accepted), input_points=len(combined),
                              inlier_points=int(np.count_nonzero(inliers)),
                              inlier_ratio=ratio, residual_rms_m=rms,
                              residual_p95_m=float(np.quantile(np.abs(residual[inliers]), .95)),
                              normal_tilt_radians=tilt,
                              minimum_xy_variance=float(spread[0]))
        if not accepted:
            self.plane_fit['reason'] = 'insufficient coherent floor support or excessive tilt'
            return False
        self.ground_plane = tuple(float(v) for v in coefficients)
        self.ground_z = self.ground_plane[2]
        self.initial_lidar_clearance = float(pose[2]-(self.ground_plane[0]*pose[0]+
                                             self.ground_plane[1]*pose[1]+self.ground_z))
        return True

    def _update_heights(self, normalized_z, ix, iy, stamp):
        """Robust per-frame bounds, then a short temporal median per XY cell.

        Unseen cells keep their last estimate; no observations are invented.
        A bad observation can be replaced when that cell is observed again.
        Single-frame outliers cannot permanently grow its vertical extent.
        """
        self.frame_low.fill(np.nan)
        self.frame_high.fill(np.nan)
        self.frame_count.fill(0)
        if not len(normalized_z):
            return
        flat = iy*self.width+ix
        order = np.lexsort((normalized_z, flat))
        ordered_cells, ordered_z = flat[order], normalized_z[order]
        cells, starts, counts = np.unique(ordered_cells, return_index=True, return_counts=True)
        trim = np.minimum(np.floor(counts*self.p['height_trim_fraction']).astype(np.int32),
                          (counts-1)//2)
        frame_low = ordered_z[starts+trim]
        frame_high = ordered_z[starts+counts-1-trim]
        slots = self.history_cursor[cells] % len(self.low_history)
        self.low_history[slots, cells] = frame_low
        self.high_history[slots, cells] = frame_high
        self.history_cursor[cells] = (slots+1) % len(self.low_history)
        self.low.ravel()[cells] = np.nanmedian(self.low_history[:, cells], axis=0)
        self.high.ravel()[cells] = np.nanmedian(self.high_history[:, cells], axis=0)
        self.count.ravel()[cells] += counts.astype(np.uint32)
        self.last_updated.ravel()[cells] = stamp
        self.frame_low.ravel()[cells] = frame_low
        self.frame_high.ravel()[cells] = frame_high
        self.frame_count.ravel()[cells] = counts
        # Only repeatedly observed vertical structure is permanent. A lone
        # high return, a terrain edge, or a stale height estimate is not enough.
        vertical_evidence = ((frame_high-frame_low) > self.p['obstacle_min_height']) & (
                             counts >= self.p['persistent_wall_min_points'])
        votes = self.wall_votes.ravel()[cells].astype(np.int16)
        votes = np.where(vertical_evidence, votes+1, votes-1)
        votes = np.clip(votes, 0, int(self.p['persistent_wall_observations']))
        self.wall_votes.ravel()[cells] = votes.astype(np.uint8)
        self.persistent_walls.ravel()[cells] |= votes >= self.p['persistent_wall_observations']

    def _classify_grid(self):
        known = self.count > 0
        allowed_floor = (known & (self.low >= self.ground_z+self.p['minimum_floor_offset']) &
                         (self.low <= self.ground_z+self.p['max_terrain_height']))
        # A pillar may have floor returns in the same XY cell. Its vertical
        # extent must still mark the column occupied, not free.
        vertical = known & ((self.high-self.low) > self.p['obstacle_min_height'])
        above_limit = known & (self.low > self.ground_z+self.p['max_terrain_height'])
        # A confirmed wall can later return only a narrow low-height band.
        # It stays occupied, but that band is not a support surface: admitting
        # it as terrain creates a spurious step/drop halo on adjacent flat floor.
        terrain_floor = np.where(allowed_floor & ~vertical & ~self.persistent_walls,
                                 self.low, np.nan)
        edge_hazard = np.zeros_like(known)
        for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1),
                       (-1, -1), (-1, 1), (1, -1), (1, 1)):
            neighbour = _shift(terrain_floor, dy, dx, np.nan)
            difference = np.abs(terrain_floor-neighbour)
            permitted = max(self.p['maximum_step'],
                            self.p['maximum_slope']*self.resolution*math.hypot(dx, dy))
            edge_hazard |= np.isfinite(neighbour) & np.isfinite(terrain_floor) & (difference > permitted)
        # Edges and uncertain height obstacles must be recomputed, not OR-ed
        # forever. Otherwise one old low outlier permanently walls off a ramp.
        # Truly supported vertical walls remain blocked under partial returns.
        self.vertical_obstacle = vertical
        self.above_limit = above_limit
        self.edge_hazard = edge_hazard
        self.occupied = self.persistent_walls | vertical | above_limit | edge_hazard
        self.floor = terrain_floor
        # Fill small holes in ground-height estimates only where free visibility
        # already exists; this does not mark unobserved cells free through walls.
        for _ in range(int(self.p['neighbour_fill_cells'])):
            lowest = np.full(self.floor.shape, np.inf, np.float32)
            highest = np.full(self.floor.shape, -np.inf, np.float32)
            hits = np.zeros(self.floor.shape, np.int16)
            total = np.zeros(self.floor.shape, np.float32)
            for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                n = _shift(self.floor, dy, dx, np.nan)
                valid = np.isfinite(n)
                lowest = np.minimum(lowest, np.where(valid, n, np.inf))
                highest = np.maximum(highest, np.where(valid, n, -np.inf))
                hits += valid
                total += np.where(valid, n, 0)
            fill = (~np.isfinite(self.floor) & self.visible_free & ~self.occupied &
                    (hits >= 2) & ((highest-lowest) <= self.p['maximum_step']))
            self.floor[fill] = total[fill]/hits[fill]

    def _visibility(self, points, pose, obstacle_mask):
        delta = points[:, :2]-pose[:2]
        ranges = np.linalg.norm(delta, axis=1)
        angles = np.arctan2(delta[:, 1], delta[:, 0])
        bins = int(self.p['ray_bins'])
        sector = np.clip(((angles+math.pi)*(bins/(2*math.pi))).astype(np.int32), 0, bins-1)
        furthest = np.zeros(bins, np.float32)
        nearest_obstacle = np.full(bins, np.inf, np.float32)
        np.maximum.at(furthest, sector, ranges)
        np.minimum.at(nearest_obstacle, sector[obstacle_mask], ranges[obstacle_mask])
        limits = np.minimum(furthest, nearest_obstacle-self.resolution*.5)
        for index in np.flatnonzero(limits > self.p['self_radius']):
            angle = (index+.5)*(2*math.pi/bins)-math.pi
            distances = np.arange(0, limits[index], self.resolution*.5)
            x = pose[0]+distances*math.cos(angle)
            y = pose[1]+distances*math.sin(angle)
            ix = np.floor((x-self.p['origin_x'])/self.resolution).astype(np.int32)
            iy = np.floor((y-self.p['origin_y'])/self.resolution).astype(np.int32)
            valid = (ix >= 0) & (ix < self.width) & (iy >= 0) & (iy < self.height)
            ix, iy = ix[valid], iy[valid]
            blocked_at = np.flatnonzero(self.occupied[iy, ix])
            if len(blocked_at):
                ix, iy = ix[:blocked_at[0]], iy[:blocked_at[0]]
            self.visible_free[iy, ix] = True
        # Odometry is LIO-estimated pose. This is observed robot occupancy, not
        # a geometric prior. Do not clear any positively observed obstacle.
        cx = int(math.floor((pose[0]-self.p['origin_x'])/self.resolution))
        cy = int(math.floor((pose[1]-self.p['origin_y'])/self.resolution))
        radius = int(math.ceil(self.p['passed_disk_radius']/self.resolution))
        for dy in range(-radius, radius+1):
            for dx in range(-radius, radius+1):
                ix, iy = cx+dx, cy+dy
                if (dx*dx+dy*dy)*self.resolution**2 <= self.p['passed_disk_radius']**2:
                    if 0 <= ix < self.width and 0 <= iy < self.height and not self.occupied[iy, ix]:
                        self.visible_free[iy, ix] = True

    def process(self, points, lidar_pose, stamp):
        """Return (int8 occupancy grid, filtered actual obstacle XYZ) or None."""
        start = time.monotonic()
        points = np.asarray(points, dtype=np.float32).reshape((-1, 3))
        pose = np.asarray(lidar_pose, dtype=float).reshape(3)
        points = points[np.isfinite(points).all(axis=1)]
        if len(points) > int(self.p['maximum_points']):
            points = points[::int(math.ceil(len(points)/self.p['maximum_points']))]
        radius = np.linalg.norm(points[:, :2]-pose[:2], axis=1)
        points = points[(radius >= self.p['self_radius']) & (radius <= self.p['maximum_range'])]
        if self.ground_z is None and not self._calibrate(points, pose, stamp):
            self.last_status = dict(ready=False, calibration_scans=len(self.calibration_values),
                                    retained_points=len(points), reason='collecting/fitting initial floor plane',
                                    plane_fit=self.plane_fit)
            return None
        # Exclude low outliers and high structures above the robot's relevant
        # vertical envelope. This mapper is for the stated low-obstacle scene.
        debug_cloud = points
        normalized_z = points[:, 2]-self.ground_plane[0]*points[:, 0]-self.ground_plane[1]*points[:, 1]
        keep = ((normalized_z >= self.ground_z+self.p['minimum_floor_offset']) &
                (normalized_z <= self.ground_z+self.p['obstacle_max_height']+.3))
        points, normalized_z = points[keep], normalized_z[keep]
        ix, iy, valid = self._indices(points)
        points, normalized_z, ix, iy = points[valid], normalized_z[valid], ix[valid], iy[valid]
        self._update_heights(normalized_z, ix, iy, stamp)
        self._classify_grid()
        local_floor = self.floor[iy, ix]
        local_floor = np.where(np.isfinite(local_floor), local_floor, self.ground_z)
        relative_height = normalized_z-local_floor
        obstacle = ((relative_height > self.p['obstacle_min_height']) &
                    (relative_height <= self.p['obstacle_max_height']))
        self._visibility(points, pose, obstacle)
        occupancy = np.full(self.low.shape, -1, np.int8)
        occupancy[self.visible_free | np.isfinite(self.floor)] = 0
        occupancy[self.occupied] = 100
        self.processed_scans += 1
        self.last_status = dict(
            ready=True, processed_scans=self.processed_scans, retained_points=len(points),
            obstacle_points=int(np.count_nonzero(obstacle)), ground_z=self.ground_z,
            ground_plane=dict(a=self.ground_plane[0], b=self.ground_plane[1], c=self.ground_plane[2],
                              equation='z = a*x + b*y + c; statistics use z-a*x-b*y'),
            plane_fit=self.plane_fit,
            initial_lidar_clearance=self.initial_lidar_clearance,
            free_cells=int(np.count_nonzero(occupancy == 0)),
            occupied_cells=int(np.count_nonzero(occupancy == 100)),
            persistent_wall_cells=int(np.count_nonzero(self.persistent_walls)),
            temporary_vertical_cells=int(np.count_nonzero(self.vertical_obstacle)),
            above_limit_cells=int(np.count_nonzero(self.above_limit)),
            terrain_edge_cells=int(np.count_nonzero(self.edge_hazard)),
            unknown_cells=int(np.count_nonzero(occupancy == -1)),
            processing_ms=round((time.monotonic()-start)*1000, 2),
            limits=dict(maximum_ground_rise=self.p['max_terrain_height'],
                        maximum_step=self.p['maximum_step'], maximum_slope=self.p['maximum_slope']),
            inputs=['cloud_registered', 'Odometry'], truth_input=False,
        )
        if self.p['debug_npz_path'] and (self.last_debug_stamp is None or
                stamp-self.last_debug_stamp >= self.p['debug_interval']):
            try:
                self.save_debug(self.p['debug_npz_path'], debug_cloud, pose, stamp, occupancy)
            except OSError as error:
                self.last_status['debug_write_error'] = str(error)
            self.last_debug_stamp = stamp
        return occupancy, points[obstacle]

    def save_debug(self, path, cloud=None, pose=None, stamp=None, occupancy=None):
        """Atomic local diagnostics; never a source for pose/control decisions."""
        path = os.path.abspath(os.path.expanduser(path))
        os.makedirs(os.path.dirname(path), exist_ok=True)
        temporary = path+'.tmp.npz'
        np.savez_compressed(
            temporary, low=self.low, high=self.high, count=self.count,
            floor=self.floor, occupied=self.occupied, persistent_walls=self.persistent_walls,
            wall_votes=self.wall_votes, edge_hazard=self.edge_hazard,
            vertical_obstacle=self.vertical_obstacle, above_limit=self.above_limit,
            last_updated=self.last_updated, frame_low=self.frame_low,
            frame_high=self.frame_high, frame_count=self.frame_count,
            low_history=self.low_history, high_history=self.high_history,
            plane=np.asarray(self.ground_plane), lastcloud=np.asarray(cloud),
            lidar_pose=np.asarray(pose), stamp=stamp,
            occupancy=np.asarray(occupancy), resolution=self.resolution,
            origin=np.asarray([self.p['origin_x'], self.p['origin_y']]),
            status_json=json.dumps(self.last_status), parameters_json=json.dumps(self.p))
        os.replace(temporary, path)


def cloud_xyz(message):
    """Read ordinary float32/float64 XYZ fields including row padding."""
    fields = {field.name: field for field in message.fields}
    endian = '>' if message.is_bigendian else '<'
    arrays = []
    for name in ('x', 'y', 'z'):
        field = fields[name]
        if field.datatype not in (7, 8):
            raise ValueError('XYZ fields must be FLOAT32 or FLOAT64')
        dtype = np.dtype(endian+('f4' if field.datatype == 7 else 'f8'))
        values = np.ndarray((message.height, message.width), dtype=dtype,
                            buffer=message.data, offset=field.offset,
                            strides=(message.row_step, message.point_step))
        arrays.append(values.reshape(-1))
    return np.column_stack(arrays).astype(np.float32, copy=False)


def main():
    import rospy
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs import point_cloud2
    from std_msgs.msg import Header, String

    rospy.init_node('terrain_mapper')
    parameters = {key: rospy.get_param('~'+key, value) for key, value in DEFAULTS.items()}
    mapper = TerrainGrid(**parameters)
    frame = rospy.get_param('~frame_id', 'camera_init').lstrip('/')
    lock = threading.Lock()
    state = dict(cloud=None, odometry=None, last_stamp=None)
    map_pub = rospy.Publisher('/traversability_map', OccupancyGrid, queue_size=1, latch=True)
    obstacle_pub = rospy.Publisher('/terrain_obstacles', PointCloud2, queue_size=1)
    status_pub = rospy.Publisher('/terrain_mapper/status', String, queue_size=1, latch=True)

    def receive_cloud(message):
        with lock:
            state['cloud'] = message

    def receive_odometry(message):
        with lock:
            state['odometry'] = message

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
        state['last_stamp'] = stamp
        p = odometry.pose.pose.position
        try:
            result = mapper.process(cloud_xyz(cloud), (p.x, p.y, p.z), stamp)
        except (ValueError, KeyError, TypeError) as error:
            rospy.logerr_throttle(5, 'terrain_mapper input rejected: '+str(error))
            return
        status_pub.publish(String(data=json.dumps(mapper.last_status)))
        if result is None:
            rospy.loginfo_throttle(3, 'terrain_mapper collecting stationary initial floor samples')
            return
        occupancy, obstacles = result
        grid = OccupancyGrid()
        grid.header = Header(stamp=cloud.header.stamp, frame_id=frame)
        grid.info.map_load_time = rospy.Time.now()
        grid.info.resolution = mapper.resolution
        grid.info.width, grid.info.height = mapper.width, mapper.height
        grid.info.origin.position.x = parameters['origin_x']
        grid.info.origin.position.y = parameters['origin_y']
        grid.info.origin.orientation.w = 1.0
        grid.data = occupancy.ravel().tolist()
        map_pub.publish(grid)
        obstacle_pub.publish(point_cloud2.create_cloud_xyz32(grid.header, obstacles.tolist()))
        rospy.loginfo_throttle(10, 'terrain_mapper floor %.3f m, free=%d occupied=%d, %.1f ms' %
            (mapper.ground_z, mapper.last_status['free_cells'], mapper.last_status['occupied_cells'],
             mapper.last_status['processing_ms']))

    rospy.Subscriber('/cloud_registered', PointCloud2, receive_cloud, queue_size=1, buff_size=2**24)
    rospy.Subscriber('/Odometry', Odometry, receive_odometry, queue_size=5)
    rospy.Timer(rospy.Duration(1.0/float(parameters['update_rate'])), update)
    rospy.loginfo('terrain_mapper uses LIO points/odometry only; low-height static terrain demonstration')
    rospy.spin()


if __name__ == '__main__':
    main()
