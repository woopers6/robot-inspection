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
    route_point,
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

    It also keeps breadcrumbs of where the robot has stood. When it stops
    making progress twice over - wedged in clutter, against something the
    depth map never saw - it retraces those breadcrumbs to ground it is
    known to be able to walk on, and picks a new frontier from there.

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
        # Keep walking the way it is already going. Without this, open ground
        # gives one frontier ring around the robot, every direction scores the
        # same, and each replan can pick a cell on a different side - so the
        # robot shuffles on the spot instead of sweeping outwards. Candidate
        # cells are down-weighted by exp(weight * (cos(turn) - 1)): straight
        # ahead keeps full score, a right-angle turn about a fifth at 1.5, a
        # reversal almost nothing. A big frontier behind still wins once
        # nothing is left ahead. 0 disables it.
        self.declare_parameter('heading_weight', 1.5)
        # Send the robot a point this far along the walkable route to the
        # frontier, not the frontier itself. The frontier is usually behind
        # something; given only that endpoint, Spot walks straight at it and
        # stops against the corner in between. Re-sent every tick, the point
        # slides along the route ahead of the robot. 0 sends the frontier.
        self.declare_parameter('goal_lookahead_m', 3.0)
        # Give up on a frontier the robot has made no progress towards for
        # this long - it is behind glass, a drop, something the map has not
        # caught - and keep away from it for a while. Without this, heading
        # persistence picks the same unreachable goal forever.
        self.declare_parameter('stuck_sec', 10.0)
        self.declare_parameter('avoid_radius_m', 2.0)
        self.declare_parameter('avoid_sec', 45.0)
        # Dropping the frontier it was heading for gets the robot out of most
        # dead ends: the next tick picks another one and it walks off. When
        # that does not work either - it is wedged in a corner, against a
        # kerb, in clutter the map never saw - there is nothing useful ahead
        # of it in any direction, so retrace the breadcrumbs instead: the
        # places it has actually stood are known-walkable by definition.
        # After backtrack_after_strikes bouts of no progress, walk back down
        # the trail until backtrack_distance_m of it is behind, then pick a
        # fresh frontier from there. 0 strikes disables the escape.
        self.declare_parameter('backtrack_after_strikes', 2)
        self.declare_parameter('backtrack_distance_m', 6.0)
        self.declare_parameter('trail_spacing_m', 1.0)
        self.declare_parameter('backtrack_arrival_m', 0.75)
        # Give up on the escape if the way back is blocked too, rather than
        # standing there re-sending a goal the robot cannot reach.
        self.declare_parameter('backtrack_timeout_sec', 40.0)
        # Forget the strike count once the robot has got this far from where
        # it was stuck; from there it is exploring normally again.
        self.declare_parameter('stuck_reset_distance_m', 3.0)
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
        self.heading_weight = self.get_parameter(
            'heading_weight'
        ).get_parameter_value().double_value
        self.goal_lookahead = self.get_parameter(
            'goal_lookahead_m'
        ).get_parameter_value().double_value
        self.stuck_sec = self.get_parameter(
            'stuck_sec'
        ).get_parameter_value().double_value
        self.avoid_radius = self.get_parameter(
            'avoid_radius_m'
        ).get_parameter_value().double_value
        self.avoid_sec = self.get_parameter(
            'avoid_sec'
        ).get_parameter_value().double_value
        self.backtrack_after_strikes = self.get_parameter(
            'backtrack_after_strikes'
        ).get_parameter_value().integer_value
        self.backtrack_distance = self.get_parameter(
            'backtrack_distance_m'
        ).get_parameter_value().double_value
        self.trail_spacing = self.get_parameter(
            'trail_spacing_m'
        ).get_parameter_value().double_value
        self.backtrack_arrival = self.get_parameter(
            'backtrack_arrival_m'
        ).get_parameter_value().double_value
        self.backtrack_timeout = self.get_parameter(
            'backtrack_timeout_sec'
        ).get_parameter_value().double_value
        self.stuck_reset_distance = self.get_parameter(
            'stuck_reset_distance_m'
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
        if self.trail_spacing <= 0.0:
            raise ValueError('trail_spacing_m must be greater than zero')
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
        # Where the last goal went, to keep heading that way, and where the
        # last *logged* goal went, so a goal re-sent every tick is not also
        # logged every tick.
        self.last_goal_xy = None
        self.last_logged_goal_xy = None
        # The frontier being headed for (last_goal_xy is the point along the
        # route to it), where the robot last made progress, and frontiers
        # given up on: (x, y, until).
        self.frontier_xy = None
        self.progress_anchor = None
        self.avoided = []
        # Breadcrumbs: ground the robot has stood on, oldest first, and the
        # escape that walks back along them. The queue holds indices into the
        # trail rather than points, so arriving at one can drop everything
        # recorded after it - that stretch led into whatever it is stuck on.
        self.trail = deque(maxlen=400)
        self.backtrack_queue = []
        self.backtrack_started = None
        # Bouts of no progress since the robot last got clear of one.
        self.stuck_strikes = 0
        self.last_strike_xy = None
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
            # Paused for scanning or the walk home. Standing still then is not
            # being stuck, so progress is measured afresh on resuming, and a
            # half-finished escape is dropped rather than resumed later in a
            # place the robot has since walked away from.
            self.progress_anchor = None
            self.backtrack_queue = []
            self.backtrack_started = None
            return
        now = time.monotonic()
        if now - self.last_goal_time < self.goal_cooldown:
            return
        robot = self.robot_position()
        if robot is None:
            return
        self.check_progress(robot, now)
        if self.home is None:
            self.home = robot[:2]
            self.get_logger().info(
                f'Latched mission start: x={robot[0]:.2f}, y={robot[1]:.2f}; '
                f'exploring within {self.exploration_radius:.1f}m of it'
            )

        # Escaping takes priority over exploring: a frontier goal now would
        # point the robot straight back at whatever it is wedged against.
        if self.backtrack_queue:
            self.backtrack_tick(robot, now)
            return
        self.record_trail(robot)

        if self.latest_map is None:
            self.publish_status('waiting for the occupancy map')
            return
        frontier = self.select_frontier(
            self.latest_map, robot[0], robot[1], self.momentum(robot)
        )
        if frontier is None:
            self.publish_status('no frontier found')
            return
        goal = self.make_goal(frontier, robot, self.latest_map.header.frame_id)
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
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )
        return translation.x, translation.y, yaw

    def check_progress(self, robot, now):
        self.avoided = [a for a in self.avoided if a[2] > now]
        anchor = self.progress_anchor
        if anchor is None or math.hypot(robot[0] - anchor[0], robot[1] - anchor[1]) >= 0.5:
            self.progress_anchor = (robot[0], robot[1], now)
            self.forget_strikes(robot)
            return
        if (
            self.frontier_xy is None
            or self.stuck_sec <= 0.0
            or now - anchor[2] < self.stuck_sec
        ):
            return
        if self.backtrack_queue:
            # Already escaping; backtrack_timeout_sec decides when to stop.
            return
        x, y = self.frontier_xy
        self.avoided.append((x, y, now + self.avoid_sec))
        self.stuck_strikes += 1
        self.last_strike_xy = (robot[0], robot[1])
        self.publish_status(
            f'no progress towards the frontier at x={x:.2f}, y={y:.2f} for '
            f'{self.stuck_sec:.0f}s; avoiding it for {self.avoid_sec:.0f}s '
            f'(stuck {self.stuck_strikes}x here)'
        )
        # Drop the momentum that kept pointing at it.
        self.frontier_xy = None
        self.last_goal_xy = None
        self.progress_anchor = (robot[0], robot[1], now)
        if (
            self.backtrack_after_strikes > 0
            and self.stuck_strikes >= self.backtrack_after_strikes
        ):
            self.begin_backtrack(robot, now)

    def forget_strikes(self, robot):
        """Clear the stuck count once the robot has walked clear of it.

        Strikes have to accumulate in one place to mean anything: two dead
        ends at opposite ends of the site are ordinary exploration, and the
        escape should not fire on them.
        """
        if self.last_strike_xy is None:
            return
        away = math.hypot(
            robot[0] - self.last_strike_xy[0],
            robot[1] - self.last_strike_xy[1],
        )
        if away >= self.stuck_reset_distance:
            self.stuck_strikes = 0
            self.last_strike_xy = None

    def record_trail(self, robot):
        """Drop a breadcrumb where the robot is standing.

        Only while exploring normally: during an escape the trail is being
        consumed, and appending to it there would lay a path back into the
        place it is walking away from.
        """
        point = (robot[0], robot[1])
        if self.trail:
            last = self.trail[-1]
            if math.hypot(point[0] - last[0], point[1] - last[1]) < self.trail_spacing:
                return
        self.trail.append(point)

    def begin_backtrack(self, robot, now):
        """Queue the walk back down the trail, newest breadcrumb first."""
        route = []
        travelled = 0.0
        previous = (robot[0], robot[1])
        for index in range(len(self.trail) - 1, -1, -1):
            point = self.trail[index]
            step = math.hypot(point[0] - previous[0], point[1] - previous[1])
            if step < self.backtrack_arrival:
                # Already standing on this one; walking to it is a no-op.
                continue
            route.append(index)
            travelled += step
            previous = point
            if travelled >= self.backtrack_distance:
                break
        if not route:
            self.publish_status(
                'stuck with no breadcrumbs to retrace; carrying on with the '
                'frontier search'
            )
            return
        self.backtrack_queue = route
        self.backtrack_started = now
        self.progress_anchor = (robot[0], robot[1], now)
        self.publish_status(
            f'stuck {self.stuck_strikes}x; retracing {len(route)} breadcrumb(s) '
            f'({travelled:.1f}m) back to ground the robot has already walked'
        )

    def backtrack_tick(self, robot, now):
        """Walk to the next breadcrumb back, or finish the escape."""
        if (
            self.backtrack_timeout > 0.0
            and self.backtrack_started is not None
            and now - self.backtrack_started >= self.backtrack_timeout
        ):
            self.end_backtrack(
                robot,
                now,
                f'retrace gave up after {self.backtrack_timeout:.0f}s',
            )
            return
        index = self.backtrack_queue[0]
        point = self.trail[index]
        if math.hypot(point[0] - robot[0], point[1] - robot[1]) <= self.backtrack_arrival:
            # Standing on it. Everything recorded after this breadcrumb led
            # into the trouble, so forget it: the next frontier is picked
            # from here, and a later escape retraces this way instead.
            while len(self.trail) > index + 1:
                self.trail.pop()
            self.backtrack_queue.pop(0)
            if not self.backtrack_queue:
                self.end_backtrack(robot, now, 'back at an earlier breadcrumb')
                return
            index = self.backtrack_queue[0]
            point = self.trail[index]
        self.publish_goal(self.make_goal(point, robot), 'retrace')

    def end_backtrack(self, robot, now, reason):
        self.backtrack_queue = []
        self.backtrack_started = None
        self.stuck_strikes = 0
        self.last_strike_xy = None
        # Nothing about the goal that led into the dead end should survive:
        # heading persistence would otherwise aim the next pick straight back
        # at it. The frontier itself stays on the avoid list until it expires.
        self.frontier_xy = None
        self.last_goal_xy = None
        self.progress_anchor = (robot[0], robot[1], now)
        self.publish_status(f'{reason}; picking a new frontier from here')

    def momentum(self, robot):
        """The direction the robot is travelling in, for heading_weight.

        The direction to the goal it is walking to, while it has one ahead of
        it; its own heading once it has got there, which is the same thing
        since goals face their direction of travel.
        """
        # The frontier, not the point along the route to it: round a corner
        # the route bends away from where the robot is really heading.
        target = getattr(self, 'frontier_xy', None) or self.last_goal_xy
        if target is not None:
            dx = target[0] - robot[0]
            dy = target[1] - robot[1]
            if math.hypot(dx, dy) > 0.5:
                return math.atan2(dy, dx)
        return robot[2]

    def select_frontier(self, grid, robot_x, robot_y, momentum=None):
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
            avoided = getattr(self, 'avoided', None)
            if avoided:
                keep = np.ones(len(cells), dtype=bool)
                for ax, ay, _ in avoided:
                    keep &= np.hypot(cell_x - ax, cell_y - ay) > self.avoid_radius
                if not keep.any():
                    continue
                cells = cells[keep]
                cell_x = cell_x[keep]
                cell_y = cell_y[keep]
            if distances is None:
                cluster_distances = np.hypot(
                    cell_x - robot_x, cell_y - robot_y
                )
                worthwhile = cluster_distances >= self.min_frontier_distance
            else:
                cluster_distances = lookup_travel_distances(
                    distances, cells[:, 1], cells[:, 0], factor
                )
                if not np.isfinite(cluster_distances).any():
                    unreachable += 1
                    continue
                worthwhile = (
                    np.isfinite(cluster_distances)
                    & (cluster_distances >= self.min_frontier_distance)
                )
                if self.max_goal_travel > 0.0:
                    worthwhile &= cluster_distances <= self.max_goal_travel
            # Cells closer than min_frontier_distance are skipped: the robot is
            # often standing right against the frontier, and walking half a
            # metre reveals nothing.
            if not worthwhile.any():
                continue

            # Score every worthwhile cell rather than just the nearest one.
            # Utility is the cluster's size, cost is the walk, and heading
            # keeps the robot sweeping one way rather than dithering between
            # sides of the same ring.
            walk = cluster_distances[worthwhile]
            goal_x = cell_x[worthwhile]
            goal_y = cell_y[worthwhile]
            scores = len(cluster) * np.exp(-walk / self.travel_decay)
            if momentum is not None and self.heading_weight > 0.0:
                bearing = np.arctan2(goal_y - robot_y, goal_x - robot_x)
                alignment = np.cos(bearing - momentum)
                scores = scores * np.exp(self.heading_weight * (alignment - 1.0))
            pick = int(np.argmax(scores))
            if scores[pick] > best_score:
                best_score = float(scores[pick])
                best = (float(goal_x[pick]), float(goal_y[pick]))
        self.frontier_xy = best
        lookahead = getattr(self, 'goal_lookahead', 0.0)
        if best is not None and distances is not None and lookahead > 0.0:
            cell = (
                math.floor((best[1] - origin_y) / resolution) // factor,
                math.floor((best[0] - origin_x) / resolution) // factor,
            )
            point = route_point(distances, cell, lookahead)
            if point is not None:
                # Centre of that coarse block, back in world coordinates.
                best = (
                    origin_x + (point[1] * factor + factor / 2.0) * resolution,
                    origin_y + (point[0] * factor + factor / 2.0) * resolution,
                )
        if best is None and unreachable:
            self.publish_status(
                f'{unreachable} frontier cluster(s) have no walkable route '
                'through mapped free space; the robot needs to map its way '
                'closer before they can be reached'
            )
        return best

    def make_goal(self, point, robot, frame=None):
        x, y = point
        yaw = math.atan2(y - robot[1], x - robot[0])
        goal = PoseStamped()
        goal.header.frame_id = frame or self.target_frame
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = x
        goal.pose.position.y = y
        yaw_to_pose(goal.pose, yaw)
        return goal

    def publish_goal(self, goal, reason):
        """Send the goal every tick, and let the goal bridge decide.

        Re-sending is what keeps the robot moving: the bridge swaps to a goal
        that has moved far enough and ignores one that has not, so a goal that
        slides outwards as the map grows is followed without the robot ever
        stopping. Only a goal that has actually moved is logged.
        """
        x = goal.pose.position.x
        y = goal.pose.position.y
        self.last_goal_time = time.monotonic()
        self.last_goal_xy = (x, y)
        self.goal_publisher.publish(goal)
        last = self.last_logged_goal_xy
        moved = last is None or math.hypot(x - last[0], y - last[1]) >= 1.0
        if moved:
            self.last_logged_goal_xy = (x, y)
        self.publish_status(
            f'published {reason} goal: x={x:.2f}, y={y:.2f}', log=moved
        )

    def publish_status(self, message, log=True):
        # Always on the topic: the mission manager reads it to tell a map with
        # frontiers left from one without.
        status = String()
        status.data = message
        self.status_publisher.publish(status)
        if log:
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
