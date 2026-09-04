import math
import time

from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener


UNKNOWN = -1
FREE = 0
OCCUPIED = 100


def bresenham(x0, y0, x1, y1):
    dx = abs(x1 - x0)
    dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    error = dx + dy
    x = x0
    y = y0

    while True:
        yield x, y
        if x == x1 and y == y1:
            break
        doubled = 2 * error
        if doubled >= dy:
            error += dy
            x += sx
        if doubled <= dx:
            error += dx
            y += sy


class CloudSource:
    """The sensor feeding the occupancy grid, and its integration budget."""

    def __init__(
        self,
        name,
        topic,
        min_z,
        max_z,
        max_range,
        max_points,
        max_free_rays,
        sensor_frame,
        update_period,
    ):
        self.name = name
        self.topic = topic
        self.min_z = min_z
        self.max_z = max_z
        self.max_range = max_range
        self.max_points = max_points
        self.max_free_rays = max_free_rays
        self.sensor_frame = sensor_frame
        self.update_period = update_period
        self.last_update = 0.0

    def due(self, now):
        return now - self.last_update >= self.update_period


class PointCloudToOccupancy(Node):
    """Accumulate Spot's depth cloud into one persistent occupancy grid.

    A cell only stays unknown when nothing has ever seen it, so the frontier
    planner chases real terrain instead of blind spots.
    """

    def __init__(self):
        super().__init__('pointcloud_to_occupancy')

        self.declare_parameter('map_topic', '/mapping/occupancy')
        self.declare_parameter('resolution', 0.10)
        self.declare_parameter('padding_m', 2.0)
        self.declare_parameter('target_frame', 'map')
        self.declare_parameter('base_frame', 'body')
        # Merge every observation into one persistent grid. Turning this
        # off makes each cloud produce a standalone map, which is only
        # useful for one-shot debugging.
        self.declare_parameter('accumulate', True)
        # Raytrace from each sensor's own pose rather than a fixed origin.
        self.declare_parameter('use_tf_scan_origin', True)
        self.declare_parameter('scan_origin_x', 0.0)
        self.declare_parameter('scan_origin_y', 0.0)

        self.declare_parameter('depth_topic', '/depth/points')
        # A backstop, not the real height filter. The depth publisher gates
        # obstacles against the ground plane it can measure per shot, which
        # is the only way to keep low clutter without painting sloping
        # ground as a wall. Setting a tight window here would silently undo
        # that, so this only catches points that are obviously wrong.
        self.declare_parameter('depth_min_z', -2.0)
        self.declare_parameter('depth_max_z', 3.0)
        # Beyond a few metres stereo depth is too noisy to write free
        # space with, so returns past this range are dropped.
        self.declare_parameter('depth_max_range_m', 5.0)
        self.declare_parameter('depth_max_points_per_update', 20000)
        # Each free ray costs a raytrace, and in the open they outnumber
        # the obstacle returns many times over. They get their own budget so
        # a field full of clearing cannot crowd out the few real obstacles.
        self.declare_parameter('depth_max_free_rays_per_update', 4000)
        # An obstacle cell is a count, not a latch. One bad stereo return -
        # a grass blade, a dust mote, a rain streak, a sun-glare artefact -
        # used to mark a cell occupied forever, because clearing rays were
        # forbidden from overwriting OCCUPIED and nothing else ever wrote to
        # it. On a noisy site that is a one-way ratchet: false obstacles only
        # ever accumulate, and the robot slowly walls itself in.
        #
        # Instead each cell carries a small hit count. Obstacle returns raise
        # it, rays that pass through lower it, and the cell is occupied while
        # the count is at or above the threshold. Real structure is hit by
        # many points every frame and sits at the ceiling immediately, so it
        # still takes sustained contradicting evidence to clear a wall.
        self.declare_parameter('obstacle_hits_to_occupy', 1)
        self.declare_parameter('obstacle_hit_ceiling', 4)
        self.declare_parameter('obstacle_miss_decay', 1)
        self.declare_parameter('depth_sensor_frame', '')
        self.declare_parameter('depth_update_period_sec', 0.5)

        map_topic = self.get_parameter(
            'map_topic'
        ).get_parameter_value().string_value
        self.resolution = self.get_parameter(
            'resolution'
        ).get_parameter_value().double_value
        self.padding = self.get_parameter(
            'padding_m'
        ).get_parameter_value().double_value
        self.target_frame = self.get_parameter(
            'target_frame'
        ).get_parameter_value().string_value
        self.base_frame = self.get_parameter(
            'base_frame'
        ).get_parameter_value().string_value
        self.hits_to_occupy = max(1, self.get_parameter(
            'obstacle_hits_to_occupy'
        ).get_parameter_value().integer_value)
        self.hit_ceiling = max(self.hits_to_occupy, self.get_parameter(
            'obstacle_hit_ceiling'
        ).get_parameter_value().integer_value)
        self.miss_decay = max(1, self.get_parameter(
            'obstacle_miss_decay'
        ).get_parameter_value().integer_value)
        self.accumulate = self.get_parameter(
            'accumulate'
        ).get_parameter_value().bool_value
        self.use_tf_scan_origin = self.get_parameter(
            'use_tf_scan_origin'
        ).get_parameter_value().bool_value
        self.scan_origin_x = self.get_parameter(
            'scan_origin_x'
        ).get_parameter_value().double_value
        self.scan_origin_y = self.get_parameter(
            'scan_origin_y'
        ).get_parameter_value().double_value

        if self.resolution <= 0.0:
            raise ValueError('resolution must be greater than zero')

        self.tf_buffer = None
        self.tf_listener = None
        if self.use_tf_scan_origin:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

        # The accumulated grid: (min_x, min_y, numpy array) or None.
        self.grid = None
        # Obstacle evidence per cell, same shape and origin as the grid.
        self.hits = None
        self.grid_min_x = 0.0
        self.grid_min_y = 0.0

        # A map is state, not a stream: a subscriber that starts late - RViz,
        # or a planner brought up after the mapper - must get the current map
        # rather than wait for the next one. TRANSIENT_LOCAL is what the ROS
        # map convention uses and what RViz's Map display requests; offering
        # the default VOLATILE instead is a silent QoS mismatch, and the map
        # simply never appears.
        self.publisher = self.create_publisher(
            OccupancyGrid,
            map_topic,
            QoSProfile(
                depth=1,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self.source = self.build_source('depth')
        self.create_subscription(
            PointCloud2,
            self.source.topic,
            self.cloud_callback,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f'Building occupancy grid {map_topic} from {self.source.topic} '
            f'(<={self.source.max_range:.1f}m)'
        )

    def build_source(self, name):
        def value(suffix):
            return self.get_parameter(f'{name}_{suffix}').get_parameter_value()

        max_z = value('max_z').double_value
        min_z = value('min_z').double_value
        if max_z <= min_z:
            raise ValueError(f'{name}_max_z must be greater than {name}_min_z')
        max_points = value('max_points_per_update').integer_value
        if max_points <= 0:
            raise ValueError(
                f'{name}_max_points_per_update must be greater than zero'
            )
        max_free_rays = value('max_free_rays_per_update').integer_value
        if max_free_rays <= 0:
            raise ValueError(
                f'{name}_max_free_rays_per_update must be greater than zero'
            )
        return CloudSource(
            name=name,
            topic=value('topic').string_value,
            min_z=min_z,
            max_z=max_z,
            max_range=value('max_range_m').double_value,
            max_points=max_points,
            max_free_rays=max_free_rays,
            # An empty sensor frame means "raytrace from the robot body",
            # which is right for a sensor mounted over the body centre.
            sensor_frame=value('sensor_frame').string_value or self.base_frame,
            update_period=value('update_period_sec').double_value,
        )

    # ---- grid management ----------------------------------------------

    def snap_down(self, value):
        return math.floor(value / self.resolution) * self.resolution

    def snap_up(self, value):
        return math.ceil(value / self.resolution) * self.resolution

    def ensure_bounds(self, min_x, min_y, max_x, max_y):
        """Grow the accumulated grid so the given extent fits inside it."""
        min_x = self.snap_down(min_x - self.padding)
        min_y = self.snap_down(min_y - self.padding)
        max_x = self.snap_up(max_x + self.padding)
        max_y = self.snap_up(max_y + self.padding)

        if self.grid is None:
            width = max(1, int(round((max_x - min_x) / self.resolution)))
            height = max(1, int(round((max_y - min_y) / self.resolution)))
            self.grid = np.full((height, width), UNKNOWN, dtype=np.int8)
            self.hits = np.zeros((height, width), dtype=np.int8)
            self.grid_min_x = min_x
            self.grid_min_y = min_y
            return

        height, width = self.grid.shape
        current_max_x = self.grid_min_x + width * self.resolution
        current_max_y = self.grid_min_y + height * self.resolution
        new_min_x = min(min_x, self.grid_min_x)
        new_min_y = min(min_y, self.grid_min_y)
        new_max_x = max(max_x, current_max_x)
        new_max_y = max(max_y, current_max_y)

        if (
            new_min_x == self.grid_min_x
            and new_min_y == self.grid_min_y
            and new_max_x == current_max_x
            and new_max_y == current_max_y
        ):
            # Common case once the site is mapped: reuse the grid in place
            # instead of reallocating it on every update.
            return

        new_width = max(1, int(round((new_max_x - new_min_x) / self.resolution)))
        new_height = max(1, int(round((new_max_y - new_min_y) / self.resolution)))
        grown = np.full((new_height, new_width), UNKNOWN, dtype=np.int8)
        grown_hits = np.zeros((new_height, new_width), dtype=np.int8)
        offset_x = int(round((self.grid_min_x - new_min_x) / self.resolution))
        offset_y = int(round((self.grid_min_y - new_min_y) / self.resolution))
        window = (
            slice(offset_y, offset_y + height),
            slice(offset_x, offset_x + width),
        )
        grown[window] = self.grid
        grown_hits[window] = self.hits
        self.grid = grown
        self.hits = grown_hits
        self.grid_min_x = new_min_x
        self.grid_min_y = new_min_y

    def world_to_cell(self, x, y):
        return (
            int(math.floor((x - self.grid_min_x) / self.resolution)),
            int(math.floor((y - self.grid_min_y) / self.resolution)),
        )

    def cell_in_bounds(self, cell):
        height, width = self.grid.shape
        return 0 <= cell[0] < width and 0 <= cell[1] < height

    # ---- integration ---------------------------------------------------

    def scan_origin(self):
        source = self.source
        if not self.use_tf_scan_origin:
            return self.scan_origin_x, self.scan_origin_y
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                source.sensor_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.25),
            )
        except TransformException as error:
            self.get_logger().warning(
                f'Cannot locate {source.sensor_frame} in {self.target_frame} '
                'for the raytrace origin: ' + str(error),
                throttle_duration_sec=10.0,
            )
            return None
        translation = transform.transform.translation
        return translation.x, translation.y

    def filter_points(self, points, origin_x, origin_y, budget):
        source = self.source
        distance = np.hypot(points[:, 0] - origin_x, points[:, 1] - origin_y)
        points = points[distance <= source.max_range]
        if len(points) <= budget:
            return points
        # Uniform stride preserves the spatial spread of the scan; taking
        # the first N returns would map only one slice of the field of view.
        stride = int(np.ceil(len(points) / budget))
        return points[::stride]

    def split_cloud(self, cloud):
        """Separate obstacle returns from no-return free rays.

        A sensor that can say "this ray reached its range limit and saw
        nothing" publishes a ``ray`` field: 0 for something it saw, 1 for a
        ray that saw nothing. That distinction is what makes open ground
        mappable - without it, an empty field produces no points, so no rays
        are traced, so no cell is ever marked free and the map stays
        unknown everywhere. A cloud with no ``ray`` field is all obstacles,
        which is the right reading of a sensor that cannot tell us.
        """
        try:
            data = point_cloud2.read_points_numpy(
                cloud,
                field_names=('x', 'y', 'z', 'ray'),
                skip_nans=True,
            )
        except Exception:
            points = point_cloud2.read_points_numpy(
                cloud,
                field_names=('x', 'y', 'z'),
                skip_nans=True,
            )
            points = np.asarray(points, dtype=np.float64).reshape((-1, 3))
            return points, np.zeros((0, 3), dtype=np.float64)

        data = np.asarray(data, dtype=np.float64).reshape((-1, 4))
        is_free = data[:, 3] > 0.5
        return data[~is_free, :3], data[is_free, :3]

    def cloud_callback(self, cloud):
        source = self.source
        now = time.monotonic()
        if not source.due(now):
            return

        points, free_ends = self.split_cloud(cloud)
        if points.size == 0 and free_ends.size == 0:
            return

        origin = self.scan_origin()
        if origin is None:
            return
        origin_x, origin_y = origin

        # The height band applies to obstacles only. A free ray's endpoint
        # is wherever the ray left the band or ran out of range, so judging
        # it by the same z window would throw away most of the clearing.
        if points.size:
            in_band = (
                (points[:, 2] >= source.min_z) & (points[:, 2] <= source.max_z)
            )
            points = points[in_band]
        obstacles = self.filter_points(
            points, origin_x, origin_y, source.max_points
        )
        free_ends = self.filter_points(
            free_ends, origin_x, origin_y, source.max_free_rays
        )
        if len(obstacles) == 0 and len(free_ends) == 0:
            self.get_logger().warning(
                'No depth points remained after map filtering',
                throttle_duration_sec=10.0,
            )
            return

        source.last_update = now
        if not self.accumulate:
            self.grid = None
            self.hits = None

        self.integrate(obstacles, free_ends, origin_x, origin_y)
        self.publish_map(
            cloud.header.stamp, len(obstacles), len(free_ends)
        )

    def integrate(self, obstacles, free_ends, origin_x, origin_y):
        extent = [point for point in (obstacles, free_ends) if len(point)]
        if not extent:
            # cloud_callback screens this out, but a sweep that returns
            # neither an obstacle nor a clearing ray is a real outcome on
            # some terrain, and it should be a no-op rather than a stack
            # trace in whatever calls this next.
            return
        span = np.vstack(extent)
        self.ensure_bounds(
            min(float(np.min(span[:, 0])), origin_x),
            min(float(np.min(span[:, 1])), origin_y),
            max(float(np.max(span[:, 0])), origin_x),
            max(float(np.max(span[:, 1])), origin_y),
        )

        origin_cell = self.world_to_cell(origin_x, origin_y)
        occupied_cells = set()
        for point in obstacles:
            end_cell = self.world_to_cell(point[0], point[1])
            if not self.cell_in_bounds(end_cell):
                continue
            self.trace_free(origin_cell, end_cell, include_end=False)
            occupied_cells.add(end_cell)

        # Rays that saw nothing clear their whole length and terminate in
        # nothing: the far end is the edge of what was sensed, not a wall.
        for point in free_ends:
            end_cell = self.world_to_cell(point[0], point[1])
            if not self.cell_in_bounds(end_cell):
                continue
            self.trace_free(origin_cell, end_cell)

        # Endpoints last, so a cell that is an obstacle for one ray and a
        # pass-through for another in the same sweep ends up occupied - the
        # sensor that saw something wins over the one that saw nothing.
        for x, y in occupied_cells:
            self.hits[y, x] = min(self.hits[y, x] + 1, self.hit_ceiling)
            self.grid[y, x] = (
                OCCUPIED if self.hits[y, x] >= self.hits_to_occupy else FREE
            )

    def trace_free(self, origin_cell, end_cell, include_end=True):
        """Clear the cells a ray passed through on its way to end_cell.

        ``include_end`` is False for a ray that ended *on* an obstacle: the
        free part of that ray stops one cell short. Clearing the endpoint
        too would spend a hit on the very cell the return just proved is
        occupied, and the two would cancel out frame after frame.
        """
        for cell in bresenham(
            origin_cell[0],
            origin_cell[1],
            end_cell[0],
            end_cell[1],
        ):
            if not include_end and cell == end_cell:
                break
            if not self.cell_in_bounds(cell):
                break
            # Do not punch a hole through an obstacle on one ray: spend a
            # hit instead. A depth ray skimming a wall costs that wall one
            # count out of its ceiling and nothing more, while a cell that
            # was only ever a noise return is back to free immediately.
            x, y = cell
            if self.hits[y, x] > 0:
                self.hits[y, x] = max(int(self.hits[y, x]) - self.miss_decay, 0)
            if self.hits[y, x] < self.hits_to_occupy:
                self.grid[y, x] = FREE

    def publish_map(self, stamp, point_count, free_ray_count=0):
        height, width = self.grid.shape
        message = OccupancyGrid()
        message.header.stamp = stamp
        message.header.frame_id = self.target_frame
        message.info.resolution = self.resolution
        message.info.width = width
        message.info.height = height
        message.info.origin.position.x = float(self.grid_min_x)
        message.info.origin.position.y = float(self.grid_min_y)
        message.info.origin.orientation.w = 1.0
        message.data = self.grid.reshape(-1).astype(int).tolist()
        self.publisher.publish(message)
        self.get_logger().info(
            f'Published occupancy grid {width}x{height} after {point_count} '
            f'depth points and {free_ray_count} free rays',
            throttle_duration_sec=5.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = PointCloudToOccupancy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        # rclpy's own SIGINT handler has usually shut the context down
        # already, and calling shutdown twice raises - which made every
        # clean Ctrl-C print a traceback and exit 1, so a normal stop was
        # indistinguishable from a crash.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
