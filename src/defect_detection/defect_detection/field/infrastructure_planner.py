import math
import time
from collections import deque

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from defect_detection.field.grid_utils import (
    lookup_travel_distances,
    travel_distance_field,
)


UNKNOWN = -1
FREE = 0
OCCUPIED = 100


def quaternion_from_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def yaw_to_pose(pose, yaw):
    (
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
    ) = quaternion_from_yaw(yaw)


def unknown_adjacent(unknown):
    """True where any of the 8 neighbours is unknown.

    A frontier is free space that borders the unexplored map edge, so we
    grow the unknown mask by one cell and intersect it with free space.
    """
    padded = np.pad(unknown, 1, mode='constant', constant_values=False)
    out = np.zeros_like(unknown)
    for dy in range(3):
        for dx in range(3):
            if dy == 1 and dx == 1:
                continue
            out |= padded[dy:dy + unknown.shape[0], dx:dx + unknown.shape[1]]
    return out


def cluster_cells(mask):
    """Group the True cells of a boolean mask into 8-connected clusters.

    Frontier cells sit on the boundary between free and unknown space, so
    they are sparse and this flood fill stays cheap even on a large grid.
    Returns a list of clusters, each a list of (x, y) cell indices.
    """
    visited = np.zeros_like(mask)
    clusters = []
    ys, xs = np.nonzero(mask)
    height, width = mask.shape
    for start_x, start_y in zip(xs.tolist(), ys.tolist()):
        if visited[start_y, start_x]:
            continue
        queue = deque([(start_x, start_y)])
        visited[start_y, start_x] = True
        component = []
        while queue:
            x, y = queue.popleft()
            component.append((x, y))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx, ny = x + dx, y + dy
                    if (
                        0 <= nx < width
                        and 0 <= ny < height
                        and mask[ny, nx]
                        and not visited[ny, nx]
                    ):
                        visited[ny, nx] = True
                        queue.append((nx, ny))
        clusters.append(component)
    return clusters


class InfrastructurePlanner(Node):
    """Time-efficient frontier explorer for the depth occupancy map.

    The map is built from the depth camera alone. Each planning tick the
    planner finds the frontier - free cells that border unexplored space -
    clusters it, and drives to the cluster with the best cost/utility
    trade-off: a large frontier (much to reveal) that is close by (little
    time to reach). Exploration is capped to a radius around the mission
    start so the robot sweeps roughly a fixed area and then declares the
    map done, which hands the mission over to the scan phase.

    Nothing here uses object detection; where the robot goes depends only
    on the shape of the map it has built so far.
    """

    def __init__(self):
        super().__init__('infrastructure_inspection_planner')

        self.declare_parameter('enabled', True)
        self.declare_parameter('map_topic', '/mapping/occupancy')
        self.declare_parameter('goal_topic', '/infrastructure/inspection_goal')
        self.declare_parameter('status_topic', '/infrastructure/planner_status')
        self.declare_parameter('target_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('goal_cooldown_sec', 20.0)
        self.declare_parameter('planning_period_sec', 5.0)
        # Ignore frontiers within this distance of the robot: it is already
        # standing there and moving a fraction of a metre reveals nothing.
        self.declare_parameter('min_frontier_distance_m', 1.0)
        # Cap exploration to a disc of this radius around the mission start
        # pose. Frontiers outside it are left alone, so the robot maps a
        # bounded area instead of chasing the map edge indefinitely.
        self.declare_parameter('exploration_radius_m', 40.0)
        # Drop specks of frontier (sensor noise, lone cells). A real map
        # edge is many cells long.
        self.declare_parameter('min_frontier_cluster_cells', 4)
        # Cost/utility trade-off. utility = cluster_size * exp(-distance /
        # travel_decay_m). A larger decay tolerates longer drives for a big
        # payoff; a smaller one keeps the robot greedy and nearby (faster).
        self.declare_parameter('travel_decay_m', 8.0)
        # Measure the distance to a frontier as a walk through *observed*
        # free space rather than as a straight line, and refuse frontiers
        # further than max_goal_travel_m away (0 disables the cap).
        #
        # With a long-range sensor a straight line is a fair estimate: by the
        # time a frontier is visible, so is most of the ground leading to it.
        # With a short-range sensor it is not - the map is a narrow tube along
        # wherever the robot has already walked, and a straight line to a
        # frontier 15 m away cuts through unmapped space that may be a wall, a
        # drop, or the far side of the building. Scoring on the real walk
        # keeps the robot expanding the edge of what it knows instead of
        # committing to goals it cannot reach.
        self.declare_parameter('use_travel_distance', False)
        self.declare_parameter('max_goal_travel_m', 0.0)
        self.declare_parameter('travel_grid_resolution_m', 0.25)
        # The mission manager pauses exploration (scan phase, walking home)
        # by publishing False here.
        self.declare_parameter(
            'allow_exploration_topic',
            '/mission/allow_exploration',
        )

        self.enabled = self.get_parameter(
            'enabled'
        ).get_parameter_value().bool_value
        map_topic = self.get_parameter(
            'map_topic'
        ).get_parameter_value().string_value
        goal_topic = self.get_parameter(
            'goal_topic'
        ).get_parameter_value().string_value
        status_topic = self.get_parameter(
            'status_topic'
        ).get_parameter_value().string_value
        self.target_frame = self.get_parameter(
            'target_frame'
        ).get_parameter_value().string_value
        self.base_frame = self.get_parameter(
            'base_frame'
        ).get_parameter_value().string_value
        self.goal_cooldown = self.get_parameter(
            'goal_cooldown_sec'
        ).get_parameter_value().double_value
        planning_period = self.get_parameter(
            'planning_period_sec'
        ).get_parameter_value().double_value
        self.min_frontier_distance = self.get_parameter(
            'min_frontier_distance_m'
        ).get_parameter_value().double_value
        self.exploration_radius = self.get_parameter(
            'exploration_radius_m'
        ).get_parameter_value().double_value
        self.min_frontier_cluster_cells = self.get_parameter(
            'min_frontier_cluster_cells'
        ).get_parameter_value().integer_value
        self.travel_decay = self.get_parameter(
            'travel_decay_m'
        ).get_parameter_value().double_value
        self.use_travel_distance = self.get_parameter(
            'use_travel_distance'
        ).get_parameter_value().bool_value
        self.max_goal_travel = self.get_parameter(
            'max_goal_travel_m'
        ).get_parameter_value().double_value
        self.travel_grid_resolution = self.get_parameter(
            'travel_grid_resolution_m'
        ).get_parameter_value().double_value
        allow_exploration_topic = self.get_parameter(
            'allow_exploration_topic'
        ).get_parameter_value().string_value

        if self.travel_decay <= 0.0:
            raise ValueError('travel_decay_m must be greater than zero')
        if self.travel_grid_resolution <= 0.0:
            raise ValueError(
                'travel_grid_resolution_m must be greater than zero'
            )
        if self.max_goal_travel > 0.0 and not self.use_travel_distance:
            raise ValueError(
                'max_goal_travel_m needs use_travel_distance=true: a straight '
                'line is not a travel distance to cap'
            )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.goal_publisher = self.create_publisher(PoseStamped, goal_topic, 10)
        self.status_publisher = self.create_publisher(String, status_topic, 10)
        self.map_subscription = self.create_subscription(
            OccupancyGrid,
            map_topic,
            self.map_callback,
            1,
        )
        self.latest_map = None
        self.last_goal_time = 0.0
        self.last_goal_key = None
        # The mission start pose, latched the first time the robot is
        # localized; the exploration radius is measured from here.
        self.home = None
        # Explore until the mission manager says otherwise. Missions that
        # run without a mission manager keep exploring indefinitely.
        self.allow_exploration = True

        self.allow_exploration_subscription = self.create_subscription(
            Bool,
            allow_exploration_topic,
            self.allow_exploration_callback,
            10,
        )

        self.timer = self.create_timer(
            max(0.5, planning_period),
            self.plan_tick,
        )

        self.get_logger().info(
            f'Infrastructure planner enabled={self.enabled}; '
            f'map={map_topic}, goal={goal_topic}, '
            f'exploration_radius={self.exploration_radius:.1f}m'
        )

    def map_callback(self, grid):
        self.latest_map = grid

    def allow_exploration_callback(self, message):
        if message.data == self.allow_exploration:
            return
        self.allow_exploration = message.data
        self.publish_status(
            'exploration resumed by the mission manager'
            if message.data
            else 'exploration paused by the mission manager'
        )

    def plan_tick(self):
        if not self.enabled or not self.allow_exploration:
            return
        now = time.monotonic()
        if now - self.last_goal_time < self.goal_cooldown:
            return
        robot = self.robot_position()
        if robot is None:
            return
        if self.home is None:
            self.home = robot
            self.get_logger().info(
                f'Latched mission start: x={robot[0]:.2f}, y={robot[1]:.2f}; '
                f'exploring within {self.exploration_radius:.1f}m of it'
            )

        if self.latest_map is None:
            self.publish_status('waiting for the occupancy map')
            return
        frontier = self.select_frontier(self.latest_map, robot[0], robot[1])
        if frontier is None:
            self.publish_status('no frontier found')
            return
        goal = self.make_frontier_goal(self.latest_map, frontier, robot)
        self.publish_goal(goal, 'map frontier')

    def robot_position(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                self.base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.25),
            )
        except TransformException as error:
            self.publish_status(
                f'waiting for localization: {self.target_frame}->{self.base_frame}: {error}'
            )
            return None
        translation = transform.transform.translation
        return translation.x, translation.y

    def select_frontier(self, grid, robot_x, robot_y):
        """Return the world (x, y) of the best frontier to drive to.

        Best = highest cost/utility score across every frontier cluster
        inside the exploration radius, where a big, nearby frontier wins.
        "Nearby" is a straight line by default, or a walk through observed
        free space when use_travel_distance is on - which is what a
        short-range sensor needs, since most of the map is then unknown and
        a straight line will happily cross it. Returns None when nothing
        worth visiting remains.
        """
        width = grid.info.width
        height = grid.info.height
        resolution = grid.info.resolution
        origin_x = grid.info.origin.position.x
        origin_y = grid.info.origin.position.y
        if width == 0 or height == 0:
            return None

        data = np.asarray(grid.data, dtype=np.int16).reshape((height, width))
        frontier = (data == FREE) & unknown_adjacent(data == UNKNOWN)
        if not frontier.any():
            return None

        distances = None
        factor = 1
        if self.use_travel_distance:
            robot_cell = (
                math.floor((robot_y - origin_y) / resolution),
                math.floor((robot_x - origin_x) / resolution),
            )
            if 0 <= robot_cell[0] < height and 0 <= robot_cell[1] < width:
                # Frontier cells sit on free space next to unknown space, so
                # the walk has to be allowed to end on one: search over free
                # cells, bounded by whichever is the real limit.
                if self.max_goal_travel > 0.0:
                    horizon = self.max_goal_travel
                elif self.exploration_radius > 0.0:
                    # Uncapped, but a frontier outside the radius is dropped
                    # anyway, so there is no point searching past the far
                    # side of that disc.
                    horizon = self.exploration_radius * 2.0
                else:
                    horizon = math.inf
                distances, factor = travel_distance_field(
                    data == FREE,
                    robot_cell,
                    resolution,
                    horizon,
                    self.travel_grid_resolution,
                )
            if distances is None:
                self.publish_status(
                    'no observed free space around the robot to measure travel '
                    'distance through; falling back to straight-line frontier '
                    'scoring this tick'
                )

        home_x, home_y = self.home if self.home is not None else (robot_x, robot_y)
        best = None
        best_score = -math.inf
        unreachable = 0
        for cluster in cluster_cells(frontier):
            if len(cluster) < self.min_frontier_cluster_cells:
                continue
            cells = np.asarray(cluster, dtype=np.int64)
            cell_x = origin_x + (cells[:, 0] + 0.5) * resolution
            cell_y = origin_y + (cells[:, 1] + 0.5) * resolution
            # Test the radius per cell, not against the cluster centroid. On
            # open ground the frontier is one ring around the robot and its
            # centroid is the robot, so a centroid test says "inside" no
            # matter where the cells are - and on a cluster straddling the
            # boundary it throws away the half that was in range.
            if self.exploration_radius > 0.0:
                inside = (
                    np.hypot(cell_x - home_x, cell_y - home_y)
                    <= self.exploration_radius
                )
                if not inside.any():
                    continue
                cells = cells[inside]
                cell_x = cell_x[inside]
                cell_y = cell_y[inside]
            if distances is None:
                # Aim at the closest cell that is far enough to be worth
                # walking to - the same rule the travel-distance branch uses
                # below, and for the same reason. Judging the cluster by its
                # centroid fails outright on open ground: the frontier is a
                # closed ring, the centroid lands on the robot, the distance
                # comes out near zero and the entire frontier is rejected as
                # "too close" on every tick, forever.
                cluster_distances = np.hypot(
                    cell_x - robot_x, cell_y - robot_y
                )
                worthwhile = cluster_distances >= self.min_frontier_distance
                if not worthwhile.any():
                    continue
                candidates = np.where(worthwhile, cluster_distances, np.inf)
                closest = int(np.argmin(candidates))
                distance = float(candidates[closest])
                nearest = (
                    int(cells[closest, 0]),
                    int(cells[closest, 1]),
                )
            else:
                # Aim at the *closest reachable* cell of the cluster instead.
                # A short-range sensor leaves one big frontier ring around
                # everywhere the robot has been, and judging that whole ring
                # by the cell nearest its centroid would put the goal on the
                # far side of it - and let one distance cap reject the entire
                # frontier while most of it was a few steps away.
                cluster_distances = lookup_travel_distances(
                    distances, cells[:, 1], cells[:, 0], factor
                )
                if not np.isfinite(cluster_distances).any():
                    unreachable += 1
                    continue
                # ...but not so close that walking there reveals nothing. The
                # robot is often standing right against the frontier ring, and
                # judging the cluster by a cell under its feet would reject
                # the whole thing.
                worthwhile = cluster_distances >= self.min_frontier_distance
                if self.max_goal_travel > 0.0:
                    worthwhile &= cluster_distances <= self.max_goal_travel
                if not worthwhile.any():
                    continue
                candidates = np.where(worthwhile, cluster_distances, np.inf)
                closest = int(np.argmin(candidates))
                distance = float(candidates[closest])
                nearest = (
                    int(cells[closest, 0]),
                    int(cells[closest, 1]),
                )
            # Utility is the whole cluster; cost is the walk to its nearest
            # worthwhile cell. Both branches now pick that cell the same way.
            score = len(cluster) * math.exp(-distance / self.travel_decay)
            if score > best_score:
                best_score = score
                best = (
                    origin_x + (nearest[0] + 0.5) * resolution,
                    origin_y + (nearest[1] + 0.5) * resolution,
                )
        if best is None and unreachable:
            self.publish_status(
                f'{unreachable} frontier cluster(s) have no walkable route '
                'through mapped free space; the robot needs to map its way '
                'closer before they can be reached'
            )
        return best

    def make_frontier_goal(self, grid, frontier, robot):
        x, y = frontier
        yaw = math.atan2(y - robot[1], x - robot[0])
        goal = PoseStamped()
        goal.header.frame_id = grid.header.frame_id or self.target_frame
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = x
        goal.pose.position.y = y
        yaw_to_pose(goal.pose, yaw)
        return goal

    def publish_goal(self, goal, reason):
        key = (
            reason,
            round(goal.pose.position.x, 2),
            round(goal.pose.position.y, 2),
        )
        if key == self.last_goal_key:
            return
        self.last_goal_key = key
        self.last_goal_time = time.monotonic()
        self.goal_publisher.publish(goal)
        self.publish_status(
            f'published {reason} goal: '
            f'x={goal.pose.position.x:.2f}, y={goal.pose.position.y:.2f}'
        )

    def publish_status(self, message):
        status = String()
        status.data = message
        self.status_publisher.publish(status)
        self.get_logger().info(message)


def main(args=None):
    rclpy.init(args=args)
    node = InfrastructurePlanner()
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
