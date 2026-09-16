from datetime import datetime, timezone
from pathlib import Path
import json
import math
import os
import time
from urllib import error as urlerror
from urllib import request as urlrequest

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener


def post_json(url, payload, timeout_sec):
    data = json.dumps(payload).encode('utf-8')
    request = urlrequest.Request(
        url,
        data=data,
        headers={'content-type': 'application/json'},
        method='POST',
    )
    with urlrequest.urlopen(request, timeout=timeout_sec) as response:
        return response.status, response.read().decode('utf-8')


def compose_body_goal_in_spot_frame(spot_x, spot_y, spot_yaw, dx, dy, dyaw):
    """Re-express a body-relative goal in Spot's command frame.

    (spot_x, spot_y, spot_yaw) is where Spot's own snapshot says the body is
    in its command frame; (dx, dy, dyaw) is the goal relative to the body as
    computed from the camera localization. Composing the two yields the SE2
    goal Spot's firmware will accept, without ever feeding Spot's pose back
    into our localization or the map.
    """
    goal_x = spot_x + math.cos(spot_yaw) * dx - math.sin(spot_yaw) * dy
    goal_y = spot_y + math.sin(spot_yaw) * dx + math.cos(spot_yaw) * dy
    return goal_x, goal_y, normalize_angle(spot_yaw + dyaw)


def travel_from_command(spot_x, spot_y, spot_yaw, goal_x, goal_y, goal_heading):
    """How far and how much the robot would turn to carry out a command."""
    distance = math.hypot(goal_x - spot_x, goal_y - spot_y)
    turn = abs(normalize_angle(goal_heading - spot_yaw))
    return distance, turn


def estimated_travel_sec(distance, turn, walk_speed, turn_speed, ceiling):
    """How long a withheld walk would plausibly have taken.

    Pacing a recorded run at roughly robot speed is the point of recording
    it: it keeps the scan gate, the console round trip and the mission
    timeouts under the same timing pressure they meet in the field. The
    ceiling is the arrival timeout, so a recorded leg can never outlast the
    one it stands in for.
    """
    walking = distance / walk_speed if walk_speed else 0.0
    turning = turn / turn_speed if turn_speed else 0.0
    return max(1.0, min(walking + turning, ceiling))


class RobotGoalBridge(Node):

    def __init__(self):
        super().__init__('infrastructure_robot_goal_bridge')

        self.declare_parameter('goal_topic', '/infrastructure/inspection_goal')
        # Walking home is not negotiable the way exploring is. These goals
        # replace whatever the robot is doing, and once the mission is
        # returning, exploration and scan-station goals are ignored - the
        # scan planner has no stop signal of its own and would otherwise
        # send the robot back out between return legs.
        self.declare_parameter('return_goal_topic', '/mission/return_goal')
        self.declare_parameter('mission_state_topic', '/mission/state')
        self.declare_parameter('waypoint_arrived_topic', '/mission/waypoint_arrived')
        self.declare_parameter('status_topic', '/infrastructure/navigation_status')
        # Told the moment Spot stops short of a goal, so the planner can mark
        # what is in the way and route around it straight away rather than
        # waiting to notice the robot has stopped making progress.
        self.declare_parameter('goal_blocked_topic', '/infrastructure/goal_blocked')
        # How far Spot's own obstacle avoidance keeps its body from anything it
        # sees, applied to every walk. Spot's default lets it pass close
        # enough to try stepping over low objects like cones; this makes it
        # go around them. 0 leaves Spot's default.
        self.declare_parameter('spot_obstacle_padding_m', 0.25)
        # While exploring, a goal is a heading to walk along, not a place to
        # stop. Once the robot is this close to one it counts as passed: no
        # stop, no wait to confirm it arrived, and the next goal is taken at
        # once. Scan stations and the walk home still stop and verify.
        self.declare_parameter('pass_through_radius_m', 1.0)
        # In tight clutter Spot refuses walks its padding will not fit. After
        # it reports being blocked, the next commands use half the padding,
        # then Spot's default, and full padding returns after this long
        # without another block.
        self.declare_parameter('padding_recover_sec', 30.0)
        # When someone takes control on the tablet mid-run, motion pauses
        # rather than taking the lease straight back - that would fight the
        # person who just intervened. Every this-many seconds the bridge
        # asks for the lease again, politely, and resumes once they have
        # released control.
        self.declare_parameter('lease_retry_sec', 5.0)
        self.declare_parameter('backend', 'dry_run')
        self.declare_parameter('navigate_action', '/navigate_to_pose')
        self.declare_parameter('spot_command_url', '')
        self.declare_parameter('spot_ip', '')
        self.declare_parameter('spot_username', '')
        self.declare_parameter('spot_password', '')
        self.declare_parameter('spot_command_frame', 'odom')
        self.declare_parameter('spot_goal_duration_sec', 30.0)
        self.declare_parameter('spot_arrival_timeout_sec', 45.0)
        self.declare_parameter('spot_auto_power_on', False)
        self.declare_parameter('spot_stand_before_move', True)
        self.declare_parameter('spot_auto_return_lease', True)
        # Take the lease even when another client already holds it. Ask
        # politely first and only take it if that is refused, so this
        # changes nothing when the lease is free. It exists because motor
        # power is tied to lease ownership: the tablet cannot hand over a
        # powered robot, and a lease stranded by a hard-killed process has
        # no one to release it.
        self.declare_parameter('spot_force_take_lease', False)
        self.declare_parameter('arrival_check_source', 'tf')
        self.declare_parameter('arrival_base_frame', 'body')
        self.declare_parameter('arrival_position_tolerance_m', 0.35)
        self.declare_parameter('arrival_yaw_tolerance_rad', 0.45)
        self.declare_parameter('arrival_stable_sec', 1.5)
        self.declare_parameter('arrival_check_period_sec', 0.25)
        # While walking, a new exploration goal at least this far from the
        # current one replaces it; closer ones are ignored as the same goal.
        # This is what lets the planner steer a robot that never stops: as the
        # map grows the frontier slides outwards and the robot follows it.
        # 0 restores wait-until-arrived.
        self.declare_parameter('goal_preempt_distance_m', 1.5)
        # How often Spot is asked how the trajectory is going. The walk is
        # watched on a timer rather than blocked on, so goals keep arriving
        # while the robot moves.
        self.declare_parameter('trajectory_poll_sec', 0.5)
        # After Spot says the trajectory is finished, how long to look for
        # the robot at the goal before calling it stopped short. Spot has
        # already stopped by then; waiting the full arrival timeout on a
        # stationary robot is what froze runs for 40 seconds at a time.
        self.declare_parameter('arrival_settle_sec', 3.0)
        self.declare_parameter('http_timeout_sec', 3.0)
        self.declare_parameter('dry_run_arrival_delay_sec', 3.0)
        self.declare_parameter(
            'record_journal_path',
            '/tmp/mission_motion_journal.jsonl',
        )
        self.declare_parameter('record_walk_speed_mps', 0.5)
        self.declare_parameter('record_turn_speed_radps', 0.5)

        return_goal_topic = self.get_parameter(
            'return_goal_topic'
        ).get_parameter_value().string_value
        mission_state_topic = self.get_parameter(
            'mission_state_topic'
        ).get_parameter_value().string_value
        goal_topic = self.get_parameter(
            'goal_topic'
        ).get_parameter_value().string_value
        waypoint_arrived_topic = self.get_parameter(
            'waypoint_arrived_topic'
        ).get_parameter_value().string_value
        goal_blocked_topic = self.get_parameter(
            'goal_blocked_topic'
        ).get_parameter_value().string_value
        self.spot_obstacle_padding = self.get_parameter(
            'spot_obstacle_padding_m'
        ).get_parameter_value().double_value
        self.pass_through_radius = self.get_parameter(
            'pass_through_radius_m'
        ).get_parameter_value().double_value
        self.padding_recover_sec = self.get_parameter(
            'padding_recover_sec'
        ).get_parameter_value().double_value
        self.lease_retry_sec = self.get_parameter(
            'lease_retry_sec'
        ).get_parameter_value().double_value
        status_topic = self.get_parameter(
            'status_topic'
        ).get_parameter_value().string_value
        navigate_action = self.get_parameter(
            'navigate_action'
        ).get_parameter_value().string_value
        self.backend = self.get_parameter(
            'backend'
        ).get_parameter_value().string_value
        self.spot_command_url = self.get_parameter(
            'spot_command_url'
        ).get_parameter_value().string_value.rstrip('/')
        self.spot_ip = self.get_parameter(
            'spot_ip'
        ).get_parameter_value().string_value
        self.spot_username = self.get_parameter(
            'spot_username'
        ).get_parameter_value().string_value
        self.spot_password = self.get_parameter(
            'spot_password'
        ).get_parameter_value().string_value
        self.spot_command_frame = self.get_parameter(
            'spot_command_frame'
        ).get_parameter_value().string_value
        self.spot_goal_duration = self.get_parameter(
            'spot_goal_duration_sec'
        ).get_parameter_value().double_value
        self.spot_arrival_timeout = self.get_parameter(
            'spot_arrival_timeout_sec'
        ).get_parameter_value().double_value
        self.spot_auto_power_on = self.get_parameter(
            'spot_auto_power_on'
        ).get_parameter_value().bool_value
        self.spot_stand_before_move = self.get_parameter(
            'spot_stand_before_move'
        ).get_parameter_value().bool_value
        self.spot_force_take_lease = self.get_parameter(
            'spot_force_take_lease'
        ).get_parameter_value().bool_value
        self.spot_auto_return_lease = self.get_parameter(
            'spot_auto_return_lease'
        ).get_parameter_value().bool_value
        self.arrival_check_source = self.get_parameter(
            'arrival_check_source'
        ).get_parameter_value().string_value
        self.arrival_base_frame = self.get_parameter(
            'arrival_base_frame'
        ).get_parameter_value().string_value
        self.arrival_position_tolerance = self.get_parameter(
            'arrival_position_tolerance_m'
        ).get_parameter_value().double_value
        self.arrival_yaw_tolerance = self.get_parameter(
            'arrival_yaw_tolerance_rad'
        ).get_parameter_value().double_value
        self.arrival_stable_sec = self.get_parameter(
            'arrival_stable_sec'
        ).get_parameter_value().double_value
        self.arrival_check_period = self.get_parameter(
            'arrival_check_period_sec'
        ).get_parameter_value().double_value
        self.goal_preempt_distance = self.get_parameter(
            'goal_preempt_distance_m'
        ).get_parameter_value().double_value
        self.trajectory_poll = self.get_parameter(
            'trajectory_poll_sec'
        ).get_parameter_value().double_value
        self.arrival_settle = self.get_parameter(
            'arrival_settle_sec'
        ).get_parameter_value().double_value
        self.http_timeout = self.get_parameter(
            'http_timeout_sec'
        ).get_parameter_value().double_value
        self.dry_run_arrival_delay = self.get_parameter(
            'dry_run_arrival_delay_sec'
        ).get_parameter_value().double_value
        self.record_journal_path = self.get_parameter(
            'record_journal_path'
        ).get_parameter_value().string_value
        self.record_walk_speed = self.get_parameter(
            'record_walk_speed_mps'
        ).get_parameter_value().double_value
        self.record_turn_speed = self.get_parameter(
            'record_turn_speed_radps'
        ).get_parameter_value().double_value

        # Record-only: talk to Spot for real -- authenticate, sync clocks,
        # read its snapshot, do the full goal maths -- and then stop short of
        # every call that can move a leg. No lease is ever taken, which is
        # what makes this safe rather than merely careful: without a lease
        # Spot's firmware rejects motion commands outright.
        self.record_only = self.backend == 'spot_sdk_record'

        self.arrival_publisher = self.create_publisher(
            String,
            waypoint_arrived_topic,
            10,
        )
        self.status_publisher = self.create_publisher(String, status_topic, 10)
        self.goal_blocked_publisher = self.create_publisher(
            String, goal_blocked_topic, 10
        )
        # Set once per goal, so a goal reported blocked by Spot is not
        # reported again when it then fails the arrival check.
        self.blocked_reported = False
        self.padding_warned = False
        # Index into PADDING_TIERS, and when Spot last reported a block.
        self.padding_tier = 0
        self.last_blocked_sec = None
        # Set when the lease was taken from us mid-run: no forced re-take.
        self.lease_paused = False
        self.lease_retry_at = 0.0
        # Whether the active goal is one to walk through rather than stop at.
        self.active_goal_passes = False
        self.goal_subscription = self.create_subscription(
            PoseStamped,
            goal_topic,
            self.goal_callback,
            10,
        )
        self.mission_state = None
        self.create_subscription(
            PoseStamped,
            return_goal_topic,
            self.return_goal_callback,
            10,
        )
        self.create_subscription(
            String,
            mission_state_topic,
            self.mission_state_callback,
            10,
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.navigation_client = ActionClient(self, NavigateToPose, navigate_action)
        self.active_goal = None
        self.active_goal_started_sec = None
        self.arrival_stable_since = None
        self.arrival_timer = None
        self.dry_run_timer = None
        self.record_timer = None
        self.command_id = None
        self.trajectory_timer = None
        self.trajectory_sent_sec = None
        self.trajectory_status = None
        self.arrival_deadline = None
        self.last_arrival_error = None
        self.last_arrival_logged = None
        self.record_seq = 0
        self.spot = None
        self.blocking_stand = None
        # Cleared whenever the robot may have sat down or lost power, so the
        # next goal powers on and stands again rather than assuming.
        self.spot_standing = False
        # Set only once every client the backend needs actually exists.
        # `self.spot` alone is not the test: it is assigned before the lease
        # is taken, so a lease failure leaves a robot object with no command
        # client behind it.
        self.spot_ready = False
        self.spot_command_client = None
        self.spot_state_client = None
        self.spot_lease_keepalive = None

        self.get_logger().info(
            f'Robot goal bridge listening on {goal_topic}; backend={self.backend}'
        )
        if self.record_only:
            self.get_logger().warning(
                'RECORD-ONLY: Spot will not be leased, powered, stood or '
                'commanded. Every goal is written to '
                f'{self.record_journal_path} instead of being walked.'
            )
            self.append_journal({
                'event': 'run_start',
                'time': utc_now(),
                'command_frame': self.spot_command_frame,
                'spot_ip': self.spot_ip,
                'walk_speed_mps': self.record_walk_speed,
                'turn_speed_radps': self.record_turn_speed,
            })

    HOMEWARD_STATES = ('RETURNING', 'AWAITING_UPLOAD', 'COMPLETE')

    def mission_state_callback(self, message):
        self.mission_state = message.data

    def goal_callback(self, goal):
        if self.mission_state in self.HOMEWARD_STATES:
            # Exploration and scan-station goals, arriving after the mission
            # has turned for home. Walking to one would undo the return.
            return
        passes = self.mission_state in (None, 'EXPLORING')
        if self.active_goal is not None:
            if not self.should_preempt(goal):
                return
            self.preempt_active_goal()
            self.start_goal(goal, replanned=True, passes=passes)
            return
        self.start_goal(goal, passes=passes)

    def should_preempt(self, goal):
        if self.goal_preempt_distance <= 0.0:
            return False
        if self.backend not in ('spot_sdk', 'spot_sdk_record'):
            return False
        active = self.active_goal
        if active.header.frame_id != goal.header.frame_id:
            return False
        moved = math.hypot(
            goal.pose.position.x - active.pose.position.x,
            goal.pose.position.y - active.pose.position.y,
        )
        return moved >= self.goal_preempt_distance

    def preempt_active_goal(self):
        """Drop the current goal without reporting it arrived.

        Spot follows the newest mobility command it is given, so sending the
        next trajectory is what actually changes where the robot walks; this
        only stops the bridge watching the old one. Every timer that could
        finish a goal is cancelled, or it would fire later and finish the
        replacement instead.
        """
        self.cancel_arrival_timer()
        self.stop_trajectory_watch()
        for name in ('record_timer', 'dry_run_timer'):
            timer = getattr(self, name)
            if timer is not None:
                timer.cancel()
                setattr(self, name, None)
        self.active_goal = None
        self.active_goal_started_sec = None
        self.arrival_stable_since = None
        self.arrival_deadline = None

    def return_goal_callback(self, goal):
        if self.active_goal is not None:
            self.preempt_active_goal()
        self.start_goal(goal)

    def report_blocked(self, detail):
        if self.blocked_reported:
            return
        self.blocked_reported = True
        self.last_blocked_sec = time.monotonic()
        if self.padding_tier < len(self.PADDING_TIERS) - 1 and self.spot_obstacle_padding > 0.0:
            self.padding_tier += 1
            self.publish_status(
                f'Spot blocked; next walks use {self.current_padding():.2f}m obstacle '
                'padding so it can fit through tighter gaps'
            )
        message = String()
        message.data = detail
        self.goal_blocked_publisher.publish(message)

    def start_goal(self, goal, replanned=False, passes=False):
        self.blocked_reported = False
        self.active_goal_passes = passes and self.pass_through_radius > 0.0
        self.active_goal = goal
        self.active_goal_started_sec = time.monotonic()
        self.arrival_stable_since = None
        self.arrival_deadline = None
        self.last_arrival_logged = None
        self.publish_status(
            f'{"replanned to" if replanned else "goal received:"} '
            f'{goal.header.frame_id} '
            f'x={goal.pose.position.x:.2f}, y={goal.pose.position.y:.2f}'
        )
        if self.backend == 'nav2':
            self.send_nav2_goal(goal)
        elif self.backend == 'http':
            self.send_http_goal(goal)
        elif self.backend in ('spot_sdk', 'spot_sdk_record'):
            self.send_spot_sdk_goal(goal)
        else:
            self.get_logger().warning(
                'Dry-run navigation backend active; no robot motion command sent'
            )
            self.dry_run_timer = self.create_timer(
                self.dry_run_arrival_delay,
                self.dry_run_arrived,
            )

    def send_nav2_goal(self, goal):
        if not self.navigation_client.server_is_ready():
            self.finish_goal('nav2 unavailable', arrived=False)
            return
        request = NavigateToPose.Goal()
        request.pose = goal
        future = self.navigation_client.send_goal_async(request)
        future.add_done_callback(self.nav2_goal_response)

    def nav2_goal_response(self, future):
        try:
            goal_handle = future.result()
        except Exception as error:
            self.finish_goal(f'nav2 request failed: {error}', arrived=False)
            return
        if not goal_handle.accepted:
            self.finish_goal('nav2 rejected goal', arrived=False)
            return
        goal_handle.get_result_async().add_done_callback(self.nav2_result)

    def nav2_result(self, future):
        try:
            wrapped = future.result()
            self.confirm_arrival_or_finish(
                f'nav2 completed with status {wrapped.status}'
            )
        except Exception as error:
            self.finish_goal(f'nav2 failed: {error}', arrived=False)

    def send_http_goal(self, goal):
        if not self.spot_command_url:
            self.finish_goal('spot_command_url is not configured', arrived=False)
            return
        payload = {
            'frame_id': goal.header.frame_id,
            'position': {
                'x': goal.pose.position.x,
                'y': goal.pose.position.y,
                'z': goal.pose.position.z,
            },
            'orientation': {
                'x': goal.pose.orientation.x,
                'y': goal.pose.orientation.y,
                'z': goal.pose.orientation.z,
                'w': goal.pose.orientation.w,
            },
        }
        try:
            status, body = post_json(
                self.spot_command_url + '/navigate_to_pose',
                payload,
                self.http_timeout,
            )
            self.confirm_arrival_or_finish(
                f'spot http command accepted: {status} {body}'
            )
        except (OSError, urlerror.URLError, TimeoutError) as error:
            self.finish_goal(f'spot http command failed: {error}', arrived=False)

    def send_spot_sdk_goal(self, goal):
        if self.lease_paused and time.monotonic() < self.lease_retry_at:
            self.finish_goal('paused: operator has control', arrived=False, quiet=True)
            return
        try:
            self.ensure_spot_connected()
            if self.lease_paused:
                self.lease_paused = False
                self.publish_status('lease is free again; resuming autonomous motion')
            goal_x, goal_y, goal_heading = self.spot_goal_coordinates(goal)
            if self.record_only:
                self.record_withheld_command(goal, goal_x, goal_y, goal_heading)
                return
            self.command_id = self.command_spot_to_goal(
                goal_x, goal_y, goal_heading
            )
            self.watch_trajectory()
        except Exception as error:
            self.stop_trajectory_watch()
            still_held = self.lease_paused and 'already claimed' in str(error).lower() \
                or self.lease_paused and 'held by someone else' in str(error)
            if self.lease_was_lost(error) or still_held:
                # Either it was just taken, or a polite retry found the
                # operator still holding it. Wait and ask again later.
                self.pause_for_operator(error)
                return
            self.finish_goal(f'spot sdk command failed: {error}', arrived=False)

    @staticmethod
    def lease_was_lost(error):
        text = f'{type(error).__name__} {error}'
        return 'LeaseUseError' in text or 'lease has not been acquired' in text

    def pause_for_operator(self, error):
        """Someone took control: stop commanding, release our side, wait."""
        first = not self.lease_paused
        self.lease_paused = True
        self.lease_retry_at = time.monotonic() + self.lease_retry_sec
        # Shut the keepalive down: it would otherwise retry a lease it no
        # longer holds every two seconds and fill the log.
        self.reset_spot_connection()
        if first:
            self.publish_status(
                'Spot\'s lease was taken by another client (usually the tablet): '
                'autonomous motion is paused and will NOT take it back. Release '
                'control on the tablet to resume. '
                f'[{error}]'
            )
        self.finish_goal('paused: operator has control', arrived=False, quiet=True)

    def spot_goal_coordinates(self, goal):
        """Express the goal as (x, y, heading) in Spot's command frame.

        Normally the mission world frame and the command frame are both
        Spot's 'vision' frame, so the goal already speaks the right dialect
        and goes straight through.

        When they differ -- a world frame Spot has no TF to -- the goal
        cannot be transformed directly. It is made body-relative with the
        mission TF, where localization says the robot is, and Spot's
        transform snapshot, read once at command time, re-expresses that
        displacement in Spot's command frame. Spot's pose is never fed back
        into localization or the map; it is only the dialect the motion
        command must be spoken in.
        """
        if goal.header.frame_id == self.spot_command_frame:
            return (
                goal.pose.position.x,
                goal.pose.position.y,
                yaw_from_quaternion(goal.pose.orientation),
            )

        if self.tf_buffer.can_transform(
            self.spot_command_frame,
            goal.header.frame_id,
            rclpy.time.Time(),
            timeout=Duration(seconds=0.25),
        ):
            transform = self.tf_buffer.lookup_transform(
                self.spot_command_frame,
                goal.header.frame_id,
                rclpy.time.Time(),
                timeout=Duration(seconds=1.0),
            )
            pose = do_transform_pose(goal.pose, transform)
            self.publish_status(
                f'goal transformed by TF into {self.spot_command_frame}'
            )
            return (
                pose.position.x,
                pose.position.y,
                yaw_from_quaternion(pose.orientation),
            )

        dx, dy, dyaw = self.body_relative_goal(goal)
        spot_x, spot_y, spot_yaw = self.spot_body_se2()
        self.publish_status(
            'camera-only goal: body-relative '
            f'dx={dx:.2f}, dy={dy:.2f}, dyaw={dyaw:.2f} composed with '
            f"Spot's snapshot pose in {self.spot_command_frame}"
        )
        return compose_body_goal_in_spot_frame(
            spot_x, spot_y, spot_yaw, dx, dy, dyaw,
        )

    def body_relative_goal(self, goal):
        """Goal relative to the robot body, from the camera localization."""
        try:
            transform = self.tf_buffer.lookup_transform(
                self.arrival_base_frame,
                goal.header.frame_id,
                rclpy.time.Time(),
                timeout=Duration(seconds=1.0),
            )
        except TransformException as error:
            raise RuntimeError(
                f'cannot express {goal.header.frame_id} goal relative to '
                f'{self.arrival_base_frame}: camera localization TF is '
                f'missing ({error})'
            ) from error
        pose = do_transform_pose(goal.pose, transform)
        return (
            pose.position.x,
            pose.position.y,
            yaw_from_quaternion(pose.orientation),
        )

    def spot_body_se2(self):
        """Spot's body pose in its command frame, from its own snapshot.

        Read once per command to translate a body-relative goal into Spot's
        dialect. This never enters the map or the pose estimate.
        """
        from bosdyn.client.frame_helpers import (
            BODY_FRAME_NAME,
            ODOM_FRAME_NAME,
            VISION_FRAME_NAME,
            get_a_tform_b,
        )

        frame_name = (
            VISION_FRAME_NAME
            if self.spot_command_frame == 'vision'
            else ODOM_FRAME_NAME
        )
        state = self.spot_state_client.get_robot_state()
        spot_tform_body = get_a_tform_b(
            state.kinematic_state.transforms_snapshot,
            frame_name,
            BODY_FRAME_NAME,
        )
        if spot_tform_body is None:
            raise RuntimeError(
                f'Spot snapshot has no {frame_name}->body transform'
            )
        se2 = spot_tform_body.get_closest_se2_transform()
        return se2.x, se2.y, se2.angle

    def command_spot_to_goal(self, goal_x, goal_y, goal_heading):
        try:
            from bosdyn.client.robot_command import RobotCommandBuilder
        except ImportError as error:
            raise RuntimeError(
                'bosdyn-client is not installed. Install requirements-field.txt '
                'on the Jetson before using ROBOT_GOAL_BACKEND=spot_sdk.'
            ) from error

        command = RobotCommandBuilder.synchro_se2_trajectory_point_command(
            goal_x=goal_x,
            goal_y=goal_y,
            goal_heading=goal_heading,
            frame_name=self.spot_command_frame,
            **self.mobility_params(),
        )
        end_time = time.time() + self.spot_goal_duration
        command_id = self.spot_command_client.robot_command(
            command,
            end_time_secs=end_time,
        )
        self.publish_status(
            'spot command sent: '
            f'{self.spot_command_frame} '
            f'x={goal_x:.2f}, y={goal_y:.2f}, yaw={goal_heading:.2f}'
        )
        return command_id

    PADDING_TIERS = (1.0, 0.5, 0.0)

    def current_padding(self):
        if (
            self.padding_tier
            and self.last_blocked_sec is not None
            and time.monotonic() - self.last_blocked_sec >= self.padding_recover_sec
        ):
            self.padding_tier = 0
            self.publish_status(
                f'no blocks for {self.padding_recover_sec:.0f}s; back to '
                f'{self.spot_obstacle_padding:.2f}m obstacle padding'
            )
        return self.spot_obstacle_padding * self.PADDING_TIERS[self.padding_tier]

    def mobility_params(self):
        """Spot's obstacle padding, as builder keyword arguments.

        Built defensively: an SDK without these fields should still walk,
        just with Spot's default padding, and say so once.
        """
        padding = self.current_padding()
        if padding <= 0.0:
            return {}
        try:
            from bosdyn.api.spot import robot_command_pb2 as spot_command_pb2
            obstacles = spot_command_pb2.ObstacleParams(
                obstacle_avoidance_padding=padding,
            )
            return {'params': spot_command_pb2.MobilityParams(obstacle_params=obstacles)}
        except Exception as error:
            if not self.padding_warned:
                self.padding_warned = True
                self.get_logger().warning(
                    f'could not set Spot obstacle padding ({error}); '
                    'walking with Spot\'s default'
                )
            return {}

    def ensure_spot_connected(self):
        """Connect, and leave nothing half-built behind if it fails.

        The lease is the step most likely to fail in the field - the tablet
        holds it until the operator releases control - and it fails after
        the robot object exists. Guarding on the robot object alone meant
        the first goal reported the real lease error and every goal after
        it reported `NoneType has no attribute robot_command`, because
        setup was skipped and the command client was still None. Releasing
        the tablet did not help: nothing ever retried.
        """
        if not self.spot_ready:
            try:
                self.connect_to_spot()
            except Exception:
                # Nothing usable was built, so drop it all and let the next
                # goal retry from scratch. Re-raise so the caller reports
                # the real cause.
                self.reset_spot_connection()
                raise
            self.spot_ready = True

        # Powering on and standing are a separate, retryable step, and a
        # failure here must NOT tear the connection down. Releasing control
        # on the tablet also cuts motor power - the two are tied together on
        # Spot - so the first goal after a handover routinely arrives at a
        # powered-off robot. Dropping the lease at that point hands it
        # straight back to the tablet, which reclaims it, and the run never
        # escapes: lease error, power error, lease error. Keep the lease and
        # try the motors again on the next goal instead.
        self.ensure_spot_ready_to_move()

    def acquire_lease(self, lease_client, LeaseKeepAlive):
        """Ask for the lease; take it only if asking was refused.

        Acquire is always tried first, so nothing is taken from anyone when
        the lease is simply free. When it is held, what happens next is the
        operator's call:

        - force_take off: report who has it and what to press. Refusing to
          take control away from a person holding a tablet is the safe
          default.
        - force_take on: take it. Motor power is tied to lease ownership, so
          the tablet cannot hand over a powered robot, and a lease stranded
          by a hard-killed process has nobody left to release it. Both are
          real situations where asking can never succeed.

        Taking the lease does not take the e-stop. The tablet keeps that
        regardless, and cutting it stops Spot whatever this code holds.
        """
        try:
            self.spot_lease_keepalive = LeaseKeepAlive(
                lease_client,
                must_acquire=True,
                return_at_exit=self.spot_auto_return_lease,
            )
            return
        except Exception as error:
            claimed = (
                'AlreadyClaimed' in type(error).__name__
                or 'already claimed' in str(error).lower()
            )
            if not claimed:
                raise
            if not self.spot_force_take_lease or self.lease_paused:
                raise RuntimeError(
                    'Spot\'s lease is held by someone else - normally the '
                    'tablet. Press "Release Control" on the tablet (keep it '
                    'powered, connected and in your hand; it is still the '
                    'e-stop). To take the lease anyway, set '
                    'SPOT_FORCE_TAKE_LEASE=true. '
                    f'[{error}]'
                ) from error

        self.publish_status(
            'lease is held by another client; TAKING it because '
            'SPOT_FORCE_TAKE_LEASE=true. Whoever was driving no longer '
            'has control - the e-stop is unaffected.'
        )
        lease_client.take()
        self.spot_lease_keepalive = LeaseKeepAlive(
            lease_client,
            must_acquire=False,
            return_at_exit=self.spot_auto_return_lease,
        )

    def ensure_spot_ready_to_move(self):
        if self.spot_standing:
            return
        if self.spot_auto_power_on and not self.spot.is_powered_on():
            self.publish_status('powering on Spot motors')
            self.spot.power_on(timeout_sec=20)
        if self.spot_stand_before_move:
            self.publish_status('commanding Spot to stand')
            self.blocking_stand(self.spot_command_client, timeout_sec=10)
        self.spot_standing = True

    def reset_spot_connection(self):
        if self.spot_lease_keepalive is not None:
            try:
                self.spot_lease_keepalive.shutdown()
            except Exception:
                pass
        self.spot_ready = False
        self.spot_standing = False
        self.spot = None
        self.spot_command_client = None
        self.spot_state_client = None
        self.spot_lease_keepalive = None

    def connect_to_spot(self):
        if not self.spot_ip:
            raise RuntimeError('spot_ip is not configured')

        try:
            import bosdyn.client
            from bosdyn.client.robot_state import RobotStateClient
            if not self.record_only:
                from bosdyn.client.lease import LeaseClient, LeaseKeepAlive
                from bosdyn.client.robot_command import (
                    RobotCommandClient,
                    blocking_stand,
                )
        except ImportError as error:
            raise RuntimeError(
                'bosdyn-client is not installed. Install requirements-field.txt '
                'on the Jetson before using ROBOT_GOAL_BACKEND=spot_sdk or '
                'spot_sdk_record (which is what `run_field.sh test` uses).'
            ) from error

        username = self.spot_username or os.environ.get('BOSDYN_CLIENT_USERNAME')
        password = self.spot_password or os.environ.get('BOSDYN_CLIENT_PASSWORD')
        if not username or not password:
            raise RuntimeError(
                'Spot credentials are not configured. Set SPOT_USERNAME and '
                'SPOT_PASSWORD in config/credentials.env or BOSDYN_CLIENT_USERNAME/'
                'BOSDYN_CLIENT_PASSWORD in the environment.'
            )

        sdk = bosdyn.client.create_standard_sdk('InfrastructureInspectionClient')
        self.spot = sdk.create_robot(self.spot_ip)
        self.spot.authenticate(username, password)
        self.spot.time_sync.wait_for_sync()

        # Read-only: used once per command to express a body-relative goal
        # in Spot's frame. Never feeds localization or the map.
        self.spot_state_client = self.spot.ensure_client(
            RobotStateClient.default_service_name
        )

        if self.record_only:
            # Stop here. Authentication, clock sync and the state client are
            # everything the recording needs, and none of them can move the
            # robot. The lease, the motor power and the command client are
            # deliberately never created.
            self.publish_status(
                f'connected to Spot at {self.spot_ip} in RECORD-ONLY mode: '
                'no lease taken, so no motion command can be accepted'
            )
            return

        lease_client = self.spot.ensure_client(LeaseClient.default_service_name)
        self.acquire_lease(lease_client, LeaseKeepAlive)
        self.spot_command_client = self.spot.ensure_client(
            RobotCommandClient.default_service_name
        )

        # Held for ensure_spot_ready_to_move, which runs per goal rather
        # than once at connect time.
        self.blocking_stand = blocking_stand
        self.publish_status(f'connected to Spot at {self.spot_ip}')

    def watch_trajectory(self):
        """Follow the walk on a timer instead of blocking until it ends.

        block_for_trajectory_cmd held this node for the whole walk: no new
        goal could be received, so the planner could not steer, and it
        logged every poll - several lines a second. A timer leaves the node
        free to take the next goal mid-stride and logs only status changes.
        """
        self.stop_trajectory_watch()
        self.trajectory_sent_sec = time.monotonic()
        self.trajectory_status = None
        self.trajectory_timer = self.create_timer(
            max(0.1, self.trajectory_poll), self.trajectory_tick
        )

    def stop_trajectory_watch(self):
        if self.trajectory_timer is not None:
            self.trajectory_timer.cancel()
            self.trajectory_timer = None

    def trajectory_tick(self):
        if self.active_goal is None or self.command_id is None:
            self.stop_trajectory_watch()
            return
        try:
            status, movement, final = self.trajectory_feedback(self.command_id)
        except Exception as error:
            self.stop_trajectory_watch()
            self.finish_goal(f'spot trajectory feedback failed: {error}',
                             arrived=False)
            return

        summary = ', '.join(v for v in (status, final) if v)
        if summary and summary != self.trajectory_status:
            self.trajectory_status = summary
            self.publish_status(f'trajectory: {summary}')

        if self.active_goal_passes and self.goal_passed():
            # Walked past it: free up for the next goal without stopping.
            self.stop_trajectory_watch()
            self.finish_goal('passed exploration goal', arrived=False, quiet=True)
            return

        status = status or ''
        finished = (
            'STOPPED' in status
            or 'AT_GOAL' in status
            or ('NEAR_GOAL' in status and 'SETTLED' in (movement or ''))
            or ('BLOCKED' in (final or '') and 'SETTLED' in (movement or ''))
        )
        timed_out = (
            time.monotonic() - self.trajectory_sent_sec
            >= self.spot_goal_duration
        )
        if not (finished or timed_out):
            return
        self.stop_trajectory_watch()
        detail = f'trajectory finished ({summary})' if finished else 'trajectory timed out'
        if 'BLOCKED' in (final or ''):
            self.report_blocked(detail)
        if self.active_goal_passes:
            # No standing still to prove it arrived: a stop near the goal is a
            # pass, a stop far from it is Spot giving up.
            error = self.arrival_error(self.active_goal)
            if error is not None and error[0] > self.pass_through_radius:
                self.last_arrival_error = error
                detail = self.stopped_short_detail()
                self.report_blocked(detail)
                self.finish_goal(detail, arrived=False)
            else:
                self.finish_goal('passed exploration goal', arrived=False, quiet=True)
            return
        if self.arrival_check_source != 'tf':
            self.finish_goal(detail)
            return
        # Spot has stopped. Confirm it is at the goal, briefly.
        self.arrival_deadline = time.monotonic() + max(
            self.arrival_settle, self.arrival_stable_sec + 0.5
        )
        self.confirm_arrival_or_finish(detail)

    def goal_passed(self):
        error = self.arrival_error(self.active_goal)
        return error is not None and error[0] <= self.pass_through_radius

    def trajectory_feedback(self, command_id):
        """Spot's own view of the walk, by enum name so any SDK version reads.

        Returns (status, body_movement_status, final_goal_status); a field the
        installed SDK does not have comes back as None.
        """
        response = self.spot_command_client.robot_command_feedback(command_id)
        se2 = (
            response.feedback.synchronized_feedback
            .mobility_command_feedback.se2_trajectory_feedback
        )

        def name(field):
            try:
                number = getattr(se2, field)
                enum = se2.DESCRIPTOR.fields_by_name[field].enum_type
                return enum.values_by_number[number].name
            except (AttributeError, KeyError):
                return None

        return name('status'), name('body_movement_status'), name('final_goal_status')

    def record_withheld_command(self, goal, goal_x, goal_y, goal_heading):
        """Write down the motion command, then decline to send it.

        Everything up to this point ran exactly as it would on a live run:
        the goal came off the same topic, the same frame maths turned it into
        Spot's dialect, and Spot's own snapshot said where the body is. The
        only difference is that the command is journalled instead of walked,
        and arrival is then declared on the clock -- the robot has not moved,
        so TF can never confirm it.
        """
        spot_x, spot_y, spot_yaw = self.spot_body_se2()
        distance, turn = travel_from_command(
            spot_x, spot_y, spot_yaw, goal_x, goal_y, goal_heading,
        )
        travel_sec = estimated_travel_sec(
            distance,
            turn,
            self.record_walk_speed,
            self.record_turn_speed,
            self.spot_arrival_timeout,
        )

        self.record_seq += 1
        self.append_journal({
            'event': 'withheld_command',
            'seq': self.record_seq,
            'time': utc_now(),
            'goal_frame': goal.header.frame_id,
            'goal': {
                'x': goal.pose.position.x,
                'y': goal.pose.position.y,
                'yaw': yaw_from_quaternion(goal.pose.orientation),
            },
            'command_frame': self.spot_command_frame,
            'would_command': {
                'goal_x': goal_x,
                'goal_y': goal_y,
                'goal_heading': goal_heading,
                'end_time_secs_from_now': self.spot_goal_duration,
            },
            'spot_body_now': {'x': spot_x, 'y': spot_y, 'yaw': spot_yaw},
            'would_travel': {
                'distance_m': distance,
                'turn_rad': turn,
                'estimated_sec': travel_sec,
            },
            'withheld': ['lease', 'power_on', 'stand', 'robot_command'],
        })
        self.publish_status(
            f'WOULD WALK {distance:.2f} m and turn {turn:.2f} rad to '
            f'{self.spot_command_frame} x={goal_x:.2f}, y={goal_y:.2f}, '
            f'yaw={goal_heading:.2f} (recorded, not sent)'
        )
        self.record_timer = self.create_timer(
            travel_sec,
            self.record_arrived,
        )

    def record_arrived(self):
        if self.record_timer is not None:
            self.record_timer.cancel()
            self.record_timer = None
        if self.active_goal is None:
            return
        self.append_journal({
            'event': 'assumed_arrival',
            'seq': self.record_seq,
            'time': utc_now(),
        })
        self.finish_goal(
            'recorded walk elapsed; arrival assumed (the robot did not move)'
        )

    def append_journal(self, entry):
        if not self.record_journal_path:
            return
        try:
            path = Path(self.record_journal_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open('a', encoding='utf-8') as handle:
                handle.write(json.dumps(entry) + '\n')
        except OSError as error:
            self.get_logger().warning(
                f'could not write the motion journal: {error}'
            )

    def dry_run_arrived(self):
        if self.active_goal is None:
            return
        if self.dry_run_timer is not None:
            self.dry_run_timer.cancel()
            self.dry_run_timer = None
        # Not confirm_arrival_or_finish: no command was sent, so the robot is
        # exactly where it was and the TF check could only ever time out.
        self.finish_goal('dry-run command elapsed; arrival assumed')

    def confirm_arrival_or_finish(self, detail):
        if self.arrival_check_source != 'tf':
            self.finish_goal(detail)
            return
        self.publish_status(f'{detail}; verifying arrival with TF')
        if self.arrival_timer is not None:
            self.arrival_timer.cancel()
        self.arrival_timer = self.create_timer(
            max(0.05, self.arrival_check_period),
            self.arrival_check_tick,
        )

    def arrival_check_tick(self):
        if self.active_goal is None:
            self.cancel_arrival_timer()
            return

        if self.arrival_deadline is not None:
            if time.monotonic() >= self.arrival_deadline:
                self.cancel_arrival_timer()
                detail = self.stopped_short_detail()
                self.report_blocked(detail)
                self.finish_goal(detail, arrived=False)
                return
        elif (
            self.active_goal_started_sec is not None
            and time.monotonic() - self.active_goal_started_sec
            > self.spot_arrival_timeout
        ):
            self.cancel_arrival_timer()
            self.finish_goal('arrival TF check timed out', arrived=False)
            return

        error = self.arrival_error(self.active_goal)
        if error is None:
            self.arrival_stable_since = None
            return
        distance_error, yaw_error = error
        self.last_arrival_error = error
        last = self.last_arrival_logged
        if (
            last is None
            or abs(distance_error - last[0]) >= 0.1
            or abs(yaw_error - last[1]) >= 0.1
        ):
            self.last_arrival_logged = error
            self.publish_status(
                'arrival check: '
                f'distance={distance_error:.2f}m, yaw={yaw_error:.2f}rad'
            )
        if (
            distance_error <= self.arrival_position_tolerance
            and yaw_error <= self.arrival_yaw_tolerance
        ):
            if self.arrival_stable_since is None:
                self.arrival_stable_since = time.monotonic()
            if time.monotonic() - self.arrival_stable_since >= self.arrival_stable_sec:
                self.cancel_arrival_timer()
                self.finish_goal(
                    'arrival verified by TF '
                    f'(distance={distance_error:.2f}m, yaw={yaw_error:.2f}rad)'
                )
            return

        self.arrival_stable_since = None

    def stopped_short_detail(self):
        if self.last_arrival_error is None:
            return 'stopped; arrival could not be confirmed'
        distance, yaw = self.last_arrival_error
        spot = f'; Spot reported {self.trajectory_status}' if self.trajectory_status else ''
        return (
            f'stopped short: {distance:.2f}m and {yaw:.2f}rad from the goal{spot}'
        )

    def arrival_error(self, goal):
        try:
            transform = self.tf_buffer.lookup_transform(
                goal.header.frame_id,
                self.arrival_base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.25),
            )
        except TransformException as error:
            self.publish_status(f'waiting for arrival TF: {error}')
            return None

        position = transform.transform.translation
        dx = goal.pose.position.x - position.x
        dy = goal.pose.position.y - position.y
        distance_error = math.hypot(dx, dy)
        current_yaw = yaw_from_quaternion(transform.transform.rotation)
        goal_yaw = yaw_from_quaternion(goal.pose.orientation)
        yaw_error = abs(normalize_angle(goal_yaw - current_yaw))
        return distance_error, yaw_error

    def cancel_arrival_timer(self):
        if self.arrival_timer is not None:
            self.arrival_timer.cancel()
            self.arrival_timer = None

    def finish_goal(self, detail, arrived=True, quiet=False):
        # Passing an exploration goal happens every few metres; logging each
        # one would bury everything else.
        if quiet:
            status = String()
            status.data = detail
            self.status_publisher.publish(status)
        else:
            self.publish_status(detail)
        if arrived:
            message = String()
            message.data = detail
            self.arrival_publisher.publish(message)
        self.active_goal = None
        self.active_goal_started_sec = None
        self.arrival_stable_since = None
        self.arrival_deadline = None
        self.last_arrival_error = None

    def publish_status(self, message):
        status = String()
        status.data = message
        self.status_publisher.publish(status)
        self.get_logger().info(message)

    def destroy_node(self):
        if self.record_timer is not None:
            self.record_timer.cancel()
            self.record_timer = None
        if self.record_only:
            self.append_journal({
                'event': 'run_end',
                'time': utc_now(),
                'withheld_commands': self.record_seq,
            })
        if self.spot_lease_keepalive is not None:
            self.spot_lease_keepalive.shutdown()
            self.spot_lease_keepalive = None
        super().destroy_node()


def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec='seconds')


def yaw_from_quaternion(rotation):
    x = rotation.x
    y = rotation.y
    z = rotation.z
    w = rotation.w
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def main(args=None):
    rclpy.init(args=args)
    node = RobotGoalBridge()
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
