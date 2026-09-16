import math
import re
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
    inflate,
    line_is_clear,
    lookup_travel_distances,
    route_cells,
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
        self.declare_parameter('goal_lookahead_m', 5.0)
        # Replan as soon as the robot is this close to the point it was sent
        # to, instead of waiting out goal_cooldown_sec. The next point is
        # then already on its way before Spot slows down for the last one.
        self.declare_parameter('advance_distance_m', 2.5)
        # When nothing is reachable with full clearance - the robot is among
        # too many obstacles - planning is retried with less clearance, a
        # finer route grid, and finally without the keep-out spots. If even
        # that finds nothing, the robot backs out the way it came, this far,
        # and tries again from there. After escape_attempts in a row with no
        # normal plan it reports no frontier, which ends exploration.
        # Stick with the frontier being walked towards. A different frontier
        # has to score this many times higher to take over while the current
        # one is still there to reach. Without it the target flips whenever
        # the map refreshes and a fragment elsewhere grows a little, and the
        # robot curls round in circles instead of sweeping.
        self.declare_parameter('commit_switch_ratio', 2.5)
        self.declare_parameter('commit_radius_m', 2.0)
        # Frontier close to ground the robot already walked, more than
        # revisit_skip_m back along its path, is worth this fraction of its
        # score. Returning to it is how a sweep turns into a loop.
        self.declare_parameter('revisit_radius_m', 2.5)
        self.declare_parameter('revisit_skip_m', 6.0)
        self.declare_parameter('revisit_factor', 0.3)
        self.declare_parameter('escape_distance_m', 2.0)
        self.declare_parameter('escape_attempts', 3)
        # Give up on a frontier the robot has made no progress towards for
        # this long - it is behind glass, a drop, something the map has not
        # caught - and keep away from it for a while. Without this, heading
        # persistence picks the same unreachable goal forever.
        self.declare_parameter('stuck_sec', 8.0)
        self.declare_parameter('avoid_radius_m', 2.0)
        self.declare_parameter('avoid_sec', 45.0)
        # Keep routes this far from anything the map marks occupied - about
        # half Spot's body width. Without it a route could run one cell from a
        # cone, and the robot walking it would be on top of the cone. At the
        # 10 cm map resolution 0.30 keeps doorways of 0.9 m and wider open;
        # 0.20 lets 0.8 m doors through, passing correspondingly closer.
        self.declare_parameter('obstacle_clearance_m', 0.30)
        # When the robot makes no progress it is usually up against something
        # the map does not show: glass, a retroreflective object the cameras
        # lost, a cone Spot will not step past. Mark a keep-out disc just
        # ahead of it, in the direction it was trying to go, so the next
        # route goes around instead of straight back into it.
        self.declare_parameter('block_ahead_m', 0.8)
        self.declare_parameter('block_radius_m', 0.5)
        self.declare_parameter('block_sec', 180.0)
        self.declare_parameter('goal_blocked_topic', '/infrastructure/goal_blocked')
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
        self.advance_distance = self.get_parameter(
            'advance_distance_m'
        ).get_parameter_value().double_value
        self.escape_distance = self.get_parameter(
            'escape_distance_m'
        ).get_parameter_value().double_value
        self.commit_switch_ratio = self.get_parameter(
            'commit_switch_ratio'
        ).get_parameter_value().double_value
        self.commit_radius = self.get_parameter(
            'commit_radius_m'
        ).get_parameter_value().double_value
        self.revisit_radius = self.get_parameter(
            'revisit_radius_m'
        ).get_parameter_value().double_value
        self.revisit_skip = self.get_parameter(
            'revisit_skip_m'
        ).get_parameter_value().double_value
        self.revisit_factor = self.get_parameter(
            'revisit_factor'
        ).get_parameter_value().double_value
        self.escape_attempts = self.get_parameter(
            'escape_attempts'
        ).get_parameter_value().integer_value
        self.stuck_sec = self.get_parameter(
            'stuck_sec'
        ).get_parameter_value().double_value
        self.avoid_radius = self.get_parameter(
            'avoid_radius_m'
        ).get_parameter_value().double_value
        self.avoid_sec = self.get_parameter(
            'avoid_sec'
        ).get_parameter_value().double_value
        self.obstacle_clearance = self.get_parameter(
            'obstacle_clearance_m'
        ).get_parameter_value().double_value
        self.block_ahead = self.get_parameter(
            'block_ahead_m'
        ).get_parameter_value().double_value
        self.block_radius = self.get_parameter(
            'block_radius_m'
        ).get_parameter_value().double_value
        self.block_sec = self.get_parameter(
            'block_sec'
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
        self.create_subscription(
            String,
            self.get_parameter('goal_blocked_topic').get_parameter_value().string_value,
            self.goal_blocked_callback,
            10,
        )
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
        # Keep-out discs from getting stuck: (x, y, until).
        self.blocked = []
        # Where the robot has recently been, newest last - known walkable
        # ground to back out along when it is boxed in.
        self.trail = deque(maxlen=80)
        self.escapes_in_a_row = 0
        self.relaxation = ''
        self.frontier_remaining = False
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
            # being stuck, so progress is measured afresh on resuming.
            self.progress_anchor = None
            return
        now = time.monotonic()
        robot = self.robot_position()
        if robot is None:
            return
        self.remember_trail(robot)
        near_goal = (
            self.last_goal_xy is not None
            and math.hypot(self.last_goal_xy[0] - robot[0],
                           self.last_goal_xy[1] - robot[1]) <= self.advance_distance
        )
        if not near_goal and now - self.last_goal_time < self.goal_cooldown:
            return
        self.check_progress(robot, now)
        if self.home is None:
            self.home = robot[:2]
            self.get_logger().info(
                f'Latched mission start: x={robot[0]:.2f}, y={robot[1]:.2f}; '
                f'exploring within {self.exploration_radius:.1f}m of it'
            )

        if self.latest_map is None:
            self.publish_status('waiting for the occupancy map')
            return
        frontier = self.select_with_fallbacks(self.latest_map, robot)
        if frontier is None:
            if not self.frontier_remaining:
                self.escapes_in_a_row = 0
                self.publish_status('no frontier found')
                return
            if self.escapes_in_a_row >= self.escape_attempts:
                self.publish_status(
                    f'no frontier found: frontier remains but none reachable after '
                    f'{self.escapes_in_a_row} attempts to back out of clutter'
                )
                return
            escape = self.escape_point(self.latest_map, robot)
            if escape is None:
                self.publish_status('no frontier found: boxed in, nowhere to back out to')
                return
            self.escapes_in_a_row += 1
            self.publish_status(
                'no reachable frontier from here even with relaxed clearance; '
                f'backing out to x={escape[0]:.2f}, y={escape[1]:.2f} '
                f'(attempt {self.escapes_in_a_row} of {self.escape_attempts})'
            )
            # Nothing ahead is reachable, so heading persistence would only
            # point back into the clutter.
            self.frontier_xy = None
            goal = self.make_frontier_goal(self.latest_map, escape, robot)
            self.publish_goal(goal, 'escape')
            return
        self.escapes_in_a_row = 0
        goal = self.make_frontier_goal(self.latest_map, frontier, robot)
        self.publish_goal(goal, 'map frontier')

    def remember_trail(self, robot):
        if not self.trail or math.hypot(robot[0] - self.trail[-1][0],
                                        robot[1] - self.trail[-1][1]) >= 0.5:
            self.trail.append((robot[0], robot[1]))

    def select_with_fallbacks(self, grid, robot):
        """Plan normally; among too many obstacles, plan with less caution.

        Each step down trades margin for the chance of getting anywhere. The
        robot is still only sent to walkable, mapped-free ground, and Spot's
        own obstacle avoidance is still on underneath.
        """
        momentum = self.momentum(robot)
        committed = self.frontier_xy
        tiers = (
            ('', None, None, None),
            ('half clearance', self.obstacle_clearance / 2.0, None, None),
            ('no clearance on a fine route grid', 0.0, None, grid.info.resolution),
            ('ignoring keep-out spots', 0.0, [], grid.info.resolution),
        )
        self.frontier_remaining = False
        for label, clearance, blocked, travel_resolution in tiers:
            best = self.select_frontier(
                grid, robot[0], robot[1], momentum,
                clearance=clearance, blocked=blocked,
                travel_resolution=travel_resolution, committed=committed,
                report=(label == tiers[-1][0]),
            )
            if best is not None:
                if label != self.relaxation:
                    self.relaxation = label
                    self.publish_status(
                        f'cluttered: planning with {label}' if label
                        else 'clear of clutter: planning with full clearance'
                    )
                return best
        return None

    def old_trail(self):
        """Trail points more than revisit_skip_m back along the path walked."""
        trail = getattr(self, 'trail', None)
        if not trail or getattr(self, 'revisit_factor', 1.0) >= 1.0:
            return None
        points = list(trail)
        walked = 0.0
        for i in range(len(points) - 1, 0, -1):
            walked += math.hypot(points[i][0] - points[i - 1][0],
                                 points[i][1] - points[i - 1][1])
            if walked >= self.revisit_skip:
                return points[:i]
        return None

    def escape_point(self, grid, robot):
        """Somewhere the robot has already stood, a little way back.

        Ground it has walked on is the one thing known to be walkable when
        the map says nothing is reachable. Newest first, so it retreats no
        further than it needs to.
        """
        width, height = grid.info.width, grid.info.height
        resolution = grid.info.resolution
        origin_x = grid.info.origin.position.x
        origin_y = grid.info.origin.position.y
        data = np.asarray(grid.data, dtype=np.int16).reshape((height, width))
        fallback = None
        for x, y in reversed(self.trail):
            if math.hypot(x - robot[0], y - robot[1]) < self.escape_distance:
                continue
            col = math.floor((x - origin_x) / resolution)
            row = math.floor((y - origin_y) / resolution)
            if 0 <= row < height and 0 <= col < width and data[row, col] != OCCUPIED:
                return x, y
            fallback = fallback or (x, y)
        if fallback is not None:
            return fallback
        # No trail yet: straight back the way it is facing.
        back = (robot[0] - self.escape_distance * math.cos(robot[2]),
                robot[1] - self.escape_distance * math.sin(robot[2]))
        col = math.floor((back[0] - origin_x) / resolution)
        row = math.floor((back[1] - origin_y) / resolution)
        if 0 <= row < height and 0 <= col < width and data[row, col] == FREE:
            return back
        return None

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
        self.blocked = [b for b in self.blocked if b[2] > now]
        anchor = self.progress_anchor
        if anchor is None or math.hypot(robot[0] - anchor[0], robot[1] - anchor[1]) >= 0.5:
            self.progress_anchor = (robot[0], robot[1], now)
            return
        if (
            self.frontier_xy is None
            or self.stuck_sec <= 0.0
            or now - anchor[2] < self.stuck_sec
        ):
            return
        x, y = self.frontier_xy
        self.avoided.append((x, y, now + self.avoid_sec))
        blocked = self.block_in_front(robot, now)
        self.publish_status(
            f'no progress towards the frontier at x={x:.2f}, y={y:.2f} for '
            f'{self.stuck_sec:.0f}s; avoiding it for {self.avoid_sec:.0f}s'
            + (
                f' and keeping {self.block_radius:.1f}m clear of '
                f'x={blocked[0]:.2f}, y={blocked[1]:.2f} for {self.block_sec:.0f}s'
                if blocked else ''
            )
        )
        # Drop the momentum that kept pointing at it.
        self.frontier_xy = None
        self.last_goal_xy = None
        self.progress_anchor = (robot[0], robot[1], now)

    def goal_blocked_callback(self, message):
        """Spot stopped short: mark what is ahead now, not in stuck_sec."""
        if not self.enabled or not self.allow_exploration:
            return
        robot = self.robot_position()
        if robot is None:
            return
        now = time.monotonic()
        blocked = self.block_in_front(robot, now)
        if blocked is None:
            return
        # Fresh progress window, and replan straight away around the block.
        self.progress_anchor = (robot[0], robot[1], now)
        self.last_goal_time = 0.0
        self.publish_status(
            f'Spot stopped short ({message.data}); keeping '
            f'{self.block_radius:.1f}m clear of x={blocked[0]:.2f}, '
            f'y={blocked[1]:.2f} for {self.block_sec:.0f}s'
        )

    def block_in_front(self, robot, now):
        """Put a keep-out disc where the robot was trying to walk."""
        if self.block_sec <= 0.0 or self.block_radius <= 0.0:
            return None
        target = self.last_goal_xy
        if target is not None and math.hypot(target[0] - robot[0], target[1] - robot[1]) > 0.1:
            heading = math.atan2(target[1] - robot[1], target[0] - robot[0])
            ahead = min(self.block_ahead,
                        math.hypot(target[0] - robot[0], target[1] - robot[1]))
        else:
            heading, ahead = robot[2], self.block_ahead
        x = robot[0] + ahead * math.cos(heading)
        y = robot[1] + ahead * math.sin(heading)
        self.blocked.append((x, y, now + self.block_sec))
        return x, y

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

    def select_frontier(self, grid, robot_x, robot_y, momentum=None,
                        clearance=None, blocked=None, travel_resolution=None,
                        committed=None, report=True):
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

        # Where the robot may actually walk: free, and not within a body's
        # clearance of anything occupied or of a spot it got stuck at.
        obstacles = data == OCCUPIED
        if blocked is None:
            blocked = getattr(self, 'blocked', None)
        if blocked:
            ys, xs = np.mgrid[0:height, 0:width]
            cell_wx = origin_x + (xs + 0.5) * resolution
            cell_wy = origin_y + (ys + 0.5) * resolution
            for bx, by, _ in blocked:
                obstacles |= np.hypot(cell_wx - bx, cell_wy - by) <= self.block_radius
        if clearance is None:
            clearance = getattr(self, 'obstacle_clearance', 0.0)
        if travel_resolution is None:
            travel_resolution = self.travel_grid_resolution
        keep_out = inflate(obstacles, math.ceil(clearance / resolution)) if clearance > 0.0 \
            else obstacles
        walkable = (data == FREE) & ~keep_out
        if frontier.any() and self.exploration_radius > 0.0:
            home = self.home if self.home is not None else (robot_x, robot_y)
            rows, cols = np.nonzero(frontier)
            within = np.hypot(origin_x + (cols + 0.5) * resolution - home[0],
                              origin_y + (rows + 0.5) * resolution - home[1])
            if (within <= self.exploration_radius).any():
                self.frontier_remaining = True
        elif frontier.any():
            self.frontier_remaining = True
        frontier &= ~keep_out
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
                    walkable,
                    robot_cell,
                    resolution,
                    horizon,
                    travel_resolution,
                )
            if distances is None:
                self.publish_status(
                    'no observed free space around the robot to measure travel '
                    'distance through; falling back to straight-line frontier '
                    'scoring this tick'
                )

        home_x, home_y = self.home if self.home is not None else (robot_x, robot_y)
        if committed is None:
            committed = getattr(self, 'frontier_xy', None)
        old_trail = self.old_trail()
        best = None
        best_score = -math.inf
        held = None
        held_score = -math.inf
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
            if old_trail is not None and self.revisit_factor < 1.0:
                near_old = np.zeros(len(scores), dtype=bool)
                for tx, ty in old_trail:
                    near_old |= np.hypot(goal_x - tx, goal_y - ty) <= self.revisit_radius
                scores = np.where(near_old, scores * self.revisit_factor, scores)
            pick = int(np.argmax(scores))
            if scores[pick] > best_score:
                best_score = float(scores[pick])
                best = (float(goal_x[pick]), float(goal_y[pick]))
            if committed is not None:
                near = np.hypot(goal_x - committed[0], goal_y - committed[1]) <= self.commit_radius
                if near.any():
                    kept = int(np.argmax(np.where(near, scores, -np.inf)))
                    if scores[kept] > held_score:
                        held_score = float(scores[kept])
                        held = (float(goal_x[kept]), float(goal_y[kept]))
        # Keep going the way it was going unless something is clearly better.
        if (
            held is not None
            and best is not None
            and best_score < getattr(self, 'commit_switch_ratio', 1.0) * held_score
        ):
            best = held
        self.frontier_xy = best
        lookahead = getattr(self, 'goal_lookahead', 0.0)
        if best is not None and distances is not None and lookahead > 0.0:
            best = self.aim_point(
                best, distances, factor, walkable,
                (robot_x, robot_y), (origin_x, origin_y), resolution, lookahead,
            )
        if best is None and unreachable and report:
            self.publish_status(
                f'{unreachable} frontier cluster(s) have no walkable route '
                'through mapped free space; the robot needs to map its way '
                'closer before they can be reached'
            )
        return best

    def aim_point(self, frontier, distances, factor, walkable, robot, origin,
                  resolution, lookahead):
        """The point to send the robot: along the route, in straight sight.

        The robot walks a straight line to whatever it is sent. A point
        simply lookahead metres along a route that bends around an obstacle
        makes that line cut the corner - straight through the cone the route
        was avoiding. So take the farthest point along the route, within
        lookahead, that the robot can walk to in a straight line on walkable
        cells. Re-planned every tick, that point slides round the obstacle
        with the robot.
        """
        origin_x, origin_y = origin

        def fine(x, y):
            return (math.floor((y - origin_y) / resolution),
                    math.floor((x - origin_x) / resolution))

        goal_fine = fine(*frontier)
        path = route_cells(distances, (goal_fine[0] // factor, goal_fine[1] // factor))
        if not path:
            return frontier
        robot_fine = fine(*robot)
        # The robot may be standing inside an obstacle's clearance margin, so
        # the first stretch of any line out of it is not held against it.
        skip = math.ceil((getattr(self, 'obstacle_clearance', 0.0) + resolution) / resolution)
        chosen = None
        for row, col in path:
            if distances[row, col] > lookahead:
                break
            cell_fine = (row * factor + factor // 2, col * factor + factor // 2)
            if line_is_clear(walkable, robot_fine, cell_fine, skip_cells=skip):
                chosen = (row, col)
        if chosen is None:
            chosen = path[min(1, len(path) - 1)]
        row, col = chosen
        return (
            origin_x + (col * factor + factor / 2.0) * resolution,
            origin_y + (row * factor + factor / 2.0) * resolution,
        )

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
            f'published {reason} goal: x={x:.2f}, y={y:.2f}', log=moved, throttle=False
        )

    LOG_REPEAT_SEC = 15.0

    def publish_status(self, message, log=True, throttle=True):
        # Always on the topic: the mission manager reads it to tell a map with
        # frontiers left from one without.
        status = String()
        status.data = message
        self.status_publisher.publish(status)
        if not log:
            return
        if throttle:
            # The same situation re-announced every tick, with only the
            # numbers changing, buries everything else in the log.
            template = re.sub(r'-?\d+(\.\d+)?', '#', message)
            now = time.monotonic()
            last = getattr(self, 'last_logged', None)
            if last is None:
                last = self.last_logged = {}
            if now - last.get(template, -math.inf) < self.LOG_REPEAT_SEC:
                return
            last[template] = now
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
