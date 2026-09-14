import json
import time
from urllib import error as urlerror
from urllib import request as urlrequest

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String


def get_json(url, timeout_sec):
    with urlrequest.urlopen(url, timeout=timeout_sec) as response:
        return json.loads(response.read().decode('utf-8'))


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


class OperatorConsoleBridge(Node):

    def __init__(self):
        super().__init__('operator_console_bridge')

        self.declare_parameter('windows_url', 'http://127.0.0.1:8765')
        self.declare_parameter('scan_required_topic', '/mission/scan_required')
        self.declare_parameter('scan_reason_topic', '/mission/scan_reason')
        self.declare_parameter('waypoint_arrived_topic', '/mission/waypoint_arrived')
        self.declare_parameter(
            'inspection_goal_topic',
            '/infrastructure/inspection_goal',
        )
        self.declare_parameter(
            'navigation_status_topic',
            '/infrastructure/navigation_status',
        )
        self.declare_parameter('request_reference_scan_on_start', True)
        self.declare_parameter('http_timeout_sec', 3.0)
        self.declare_parameter('request_cooldown_sec', 10.0)
        # The X7 writes its scans to its own SD card, so completion never
        # arrives over ROS. Poll the Windows app instead and report it, or
        # the planner would hold position until its scan timeout on every
        # single station.
        self.declare_parameter('scan_complete_topic', '/mission/scan_complete')
        self.declare_parameter('status_poll_period_sec', 2.0)
        # The robot parks in SCAN and waits for the operator to release it to
        # the next station. 0 means wait for the operator indefinitely (only
        # a "Next scan location" press releases the robot). Set it above zero
        # to add a safety net that releases the robot after that many seconds.
        self.declare_parameter('scan_timeout_sec', 0.0)
        # Closes the mission once the operator has filed the E57 that the
        # scanner held on its own storage for the whole run.
        self.declare_parameter('upload_complete_topic', '/mission/upload_complete')
        # Finish Mission means "walk home and stop", from whatever the robot
        # is doing. Closing the mission alone only mattered once the robot
        # was already home, so the button did nothing while exploring.
        self.declare_parameter('return_home_topic', '/mission/return_home')

        self.windows_url = self.get_parameter(
            'windows_url'
        ).get_parameter_value().string_value.rstrip('/')
        scan_required_topic = self.get_parameter(
            'scan_required_topic'
        ).get_parameter_value().string_value
        scan_reason_topic = self.get_parameter(
            'scan_reason_topic'
        ).get_parameter_value().string_value
        waypoint_arrived_topic = self.get_parameter(
            'waypoint_arrived_topic'
        ).get_parameter_value().string_value
        inspection_goal_topic = self.get_parameter(
            'inspection_goal_topic'
        ).get_parameter_value().string_value
        navigation_status_topic = self.get_parameter(
            'navigation_status_topic'
        ).get_parameter_value().string_value
        self.request_reference_scan_on_start = self.get_parameter(
            'request_reference_scan_on_start'
        ).get_parameter_value().bool_value
        self.http_timeout = self.get_parameter(
            'http_timeout_sec'
        ).get_parameter_value().double_value
        self.request_cooldown = self.get_parameter(
            'request_cooldown_sec'
        ).get_parameter_value().double_value
        scan_complete_topic = self.get_parameter(
            'scan_complete_topic'
        ).get_parameter_value().string_value
        status_poll_period = self.get_parameter(
            'status_poll_period_sec'
        ).get_parameter_value().double_value
        self.scan_timeout = self.get_parameter(
            'scan_timeout_sec'
        ).get_parameter_value().double_value
        return_home_topic = self.get_parameter(
            'return_home_topic'
        ).get_parameter_value().string_value
        upload_complete_topic = self.get_parameter(
            'upload_complete_topic'
        ).get_parameter_value().string_value

        self.scan_in_flight = False
        self.scan_started = 0.0
        self.scans_completed = None
        self.upload_reported = False

        self.last_reason = ''
        self.last_scan_request_time = None
        self.last_goal = None
        self.reference_requested = False
        self.suppress_next_scan_required = False

        self.scan_request_publisher = self.create_publisher(
            Bool,
            scan_required_topic,
            10,
        )
        self.scan_complete_publisher = self.create_publisher(
            Bool,
            scan_complete_topic,
            10,
        )
        self.return_home_publisher = self.create_publisher(
            Bool, return_home_topic, 10
        )
        self.upload_complete_publisher = self.create_publisher(
            Bool,
            upload_complete_topic,
            10,
        )

        self.scan_subscription = self.create_subscription(
            Bool,
            scan_required_topic,
            self.scan_required_callback,
            10,
        )
        self.reason_subscription = self.create_subscription(
            String,
            scan_reason_topic,
            self.scan_reason_callback,
            10,
        )
        self.arrival_subscription = self.create_subscription(
            String,
            waypoint_arrived_topic,
            self.waypoint_arrived_callback,
            10,
        )
        self.inspection_goal_subscription = self.create_subscription(
            PoseStamped,
            inspection_goal_topic,
            self.inspection_goal_callback,
            10,
        )
        self.navigation_status_subscription = self.create_subscription(
            String,
            navigation_status_topic,
            self.navigation_status_callback,
            10,
        )
        self.timer = self.create_timer(1.0, self.startup_tick)
        self.status_timer = self.create_timer(
            max(0.5, status_poll_period),
            self.poll_scan_status,
        )
        self.get_logger().info(f'Operator console bridge targeting {self.windows_url}')
        self.post(
            '/jetson_ready',
            {
                'status': 'ros_started',
                'node': 'operator_console_bridge',
            },
        )
        self.post_status('Jetson Ready', 'ROS stack started')

    def startup_tick(self):
        if self.reference_requested or not self.request_reference_scan_on_start:
            return
        self.reference_requested = True
        self.open_scan_watcher_gate()
        self.post_status('Scanning', 'Requesting initial reference scan')
        self.send_scan_request(
            {
                'scan_type': 'reference',
                'reason': 'initial reference scan at station',
            },
            bypass_cooldown=True,
        )

    def scan_reason_callback(self, message):
        self.last_reason = message.data

    def scan_required_callback(self, message):
        if not message.data:
            return
        if self.suppress_next_scan_required:
            self.suppress_next_scan_required = False
            return
        self.post_status('Scanning', self.last_reason or 'Requesting defect rescan')
        self.send_scan_request(
            {
                'scan_type': 'defect_rescan',
                'reason': self.last_reason or 'scan requested by the planner',
            },
        )

    def inspection_goal_callback(self, goal):
        self.last_goal = {
            'frame_id': goal.header.frame_id,
            'x': goal.pose.position.x,
            'y': goal.pose.position.y,
            'z': goal.pose.position.z,
        }
        self.post_status(
            'Navigating',
            (
                'Infrastructure inspection goal: '
                f'x={goal.pose.position.x:.2f}, '
                f'y={goal.pose.position.y:.2f}'
            ),
        )

    def navigation_status_callback(self, message):
        self.post_status('Navigating', message.data)

    def waypoint_arrived_callback(self, message):
        payload = {
            'reason': message.data,
            'goal': self.last_goal,
        }
        self.post_status('Waypoint Arrived', message.data)
        self.open_scan_watcher_gate()
        self.post('/waypoint_arrived', payload)

    def open_scan_watcher_gate(self):
        self.suppress_next_scan_required = True
        message = Bool()
        message.data = True
        self.scan_request_publisher.publish(message)

    def send_scan_request(self, payload, bypass_cooldown=False):
        now = time.monotonic()
        if (
            not bypass_cooldown
            and self.last_scan_request_time is not None
            and now - self.last_scan_request_time < self.request_cooldown
        ):
            self.get_logger().debug('Skipping duplicate Windows scan request')
            return
        self.last_scan_request_time = now
        self.scan_in_flight = True
        self.scan_started = now
        self.post('/scan_request', payload)

    def poll_scan_status(self):
        """Track scan completion and the end-of-mission E57 upload."""
        if not self.scan_in_flight and self.upload_reported:
            return

        now = time.monotonic()
        try:
            status = get_json(self.windows_url + '/status', self.http_timeout)
        except (OSError, urlerror.URLError, TimeoutError, ValueError) as error:
            self.get_logger().warning(
                f'Cannot read Windows bridge status: {error}',
                throttle_duration_sec=15.0,
            )
            status = None

        if status is not None:
            # The mission manager parks at the start pose and waits here.
            # Closing it is the operator saying the run is over; filing a
            # scan file through the console is optional and most runs skip
            # it, so either signal ends the mission.
            filed = status.get('uploaded_e57')
            finished = status.get('mission_finished')
            if not self.upload_reported and (filed or finished):
                self.upload_reported = True
                self.return_home_publisher.publish(Bool(data=True))
                self.upload_complete_publisher.publish(Bool(data=True))
                if filed:
                    self.get_logger().info(
                        f'Operator closed the mission and filed a scan: {filed}'
                    )
                else:
                    self.get_logger().info('Operator closed the mission')

            completed = status.get('scans_completed')
            if self.scans_completed is None:
                self.scans_completed = completed
            elif (
                self.scan_in_flight
                and completed is not None
                and completed != self.scans_completed
            ):
                self.scans_completed = completed
                self.publish_scan_complete('the console reported the scan finished')
                return

        if (
            self.scan_in_flight
            and self.scan_timeout > 0.0
            and now - self.scan_started > self.scan_timeout
        ):
            self.publish_scan_complete(
                f'no operator release within {self.scan_timeout:.0f}s; '
                'releasing the robot anyway'
            )

    def publish_scan_complete(self, reason):
        self.scan_in_flight = False
        message = Bool()
        message.data = True
        self.scan_complete_publisher.publish(message)
        self.get_logger().info(f'Scan complete: {reason}')

    def post(self, path, payload):
        url = self.windows_url + path
        try:
            status, body = post_json(url, payload, self.http_timeout)
            self.get_logger().info(f'POST {path} -> {status}: {body}')
        except (OSError, urlerror.URLError, TimeoutError) as error:
            self.get_logger().warning(f'POST {path} failed: {error}')

    def post_status(self, state, detail=''):
        self.post('/process_status', {'state': state, 'detail': detail})


def main(args=None):
    rclpy.init(args=args)
    node = OperatorConsoleBridge()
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
