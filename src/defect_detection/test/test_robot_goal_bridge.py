import json
import math
import os

from geometry_msgs.msg import PoseStamped, TransformStamped
import pytest
import rclpy

from defect_detection.field.robot_goal_bridge import (
    RobotGoalBridge,
    compose_body_goal_in_spot_frame,
    estimated_travel_sec,
    normalize_angle,
    travel_from_command,
)


@pytest.mark.parametrize(
    ('angle', 'expected'),
    [
        (0.0, 0.0),
        (math.pi, math.pi),
        (-math.pi, -math.pi),
        (3.0 * math.pi, math.pi),
        (-3.0 * math.pi, -math.pi),
        (2.5 * math.pi, 0.5 * math.pi),
    ],
)
def test_normalize_angle(angle, expected):
    assert normalize_angle(angle) == pytest.approx(expected)


def make_transform(x, y, yaw):
    transform = TransformStamped()
    transform.header.frame_id = 'map'
    transform.child_frame_id = 'body'
    transform.transform.translation.x = x
    transform.transform.translation.y = y
    transform.transform.rotation.z = math.sin(yaw / 2.0)
    transform.transform.rotation.w = math.cos(yaw / 2.0)
    return transform


def make_goal(x, y, yaw):
    goal = PoseStamped()
    goal.header.frame_id = 'map'
    goal.pose.position.x = x
    goal.pose.position.y = y
    goal.pose.orientation.z = math.sin(yaw / 2.0)
    goal.pose.orientation.w = math.cos(yaw / 2.0)
    return goal


def test_arrival_error_uses_tf_distance_and_yaw():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = RobotGoalBridge()
    try:
        now = node.get_clock().now().to_msg()
        transform = make_transform(1.0, 2.0, 0.25)
        transform.header.stamp = now
        node.tf_buffer.set_transform(transform, 'test')

        distance_error, yaw_error = node.arrival_error(make_goal(1.1, 2.2, 0.35))

        assert distance_error == pytest.approx(math.hypot(0.1, 0.2))
        assert yaw_error == pytest.approx(0.10)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_compose_body_goal_identity_spot_pose():
    # Spot at its own origin: the body-relative goal passes straight through.
    assert compose_body_goal_in_spot_frame(0.0, 0.0, 0.0, 2.0, 1.0, 0.5) == (
        pytest.approx(2.0),
        pytest.approx(1.0),
        pytest.approx(0.5),
    )


def test_compose_body_goal_rotates_with_spot_heading():
    # Spot at (10, 5) facing +90 deg: "2m ahead, 1m left" of the body lands
    # at (10 - 1, 5 + 2) in Spot's frame, heading rotated with the body.
    x, y, heading = compose_body_goal_in_spot_frame(
        10.0, 5.0, math.pi / 2.0, 2.0, 1.0, 0.25,
    )
    assert x == pytest.approx(9.0)
    assert y == pytest.approx(7.0)
    assert heading == pytest.approx(math.pi / 2.0 + 0.25)


def test_compose_body_goal_normalizes_heading():
    _, _, heading = compose_body_goal_in_spot_frame(
        0.0, 0.0, math.pi, 0.0, 0.0, math.pi,
    )
    assert -math.pi <= heading <= math.pi


def test_body_relative_goal_uses_camera_tf():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = RobotGoalBridge()
    try:
        # Camera localization: map->body has the robot at (1, 2) yaw 0.
        transform = make_transform(1.0, 2.0, 0.0)
        transform.header.stamp = node.get_clock().now().to_msg()
        node.tf_buffer.set_transform(transform, 'test')

        dx, dy, dyaw = node.body_relative_goal(make_goal(3.0, 2.0, 0.5))

        # Goal at (3, 2) is 2m straight ahead of the body.
        assert dx == pytest.approx(2.0)
        assert dy == pytest.approx(0.0)
        assert dyaw == pytest.approx(0.5)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_arrival_error_identifies_far_pose():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = RobotGoalBridge()
    try:
        transform = make_transform(0.0, 0.0, 0.0)
        transform.header.stamp = node.get_clock().now().to_msg()
        node.tf_buffer.set_transform(transform, 'test')

        distance_error, yaw_error = node.arrival_error(make_goal(2.0, 0.0, 1.0))

        assert distance_error == pytest.approx(2.0)
        assert yaw_error == pytest.approx(1.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_travel_from_command_measures_the_walk_and_the_turn():
    # Spot at (1, -0.5) facing 0.2 rad, commanded to (4, 2.5) facing 1.0.
    distance, turn = travel_from_command(1.0, -0.5, 0.2, 4.0, 2.5, 1.0)
    assert distance == pytest.approx(math.hypot(3.0, 3.0))
    assert turn == pytest.approx(0.8)


def test_travel_from_command_takes_the_short_way_round():
    # Turning from +170 deg to -170 deg is 20 deg, not 340.
    _, turn = travel_from_command(
        0.0, 0.0, math.radians(170.0), 0.0, 0.0, math.radians(-170.0),
    )
    assert turn == pytest.approx(math.radians(20.0))


def test_estimated_travel_adds_walking_and_turning():
    # 4 m at 0.5 m/s is 8 s; 1 rad at 0.5 rad/s is another 2 s.
    assert estimated_travel_sec(4.0, 1.0, 0.5, 0.5, 45.0) == pytest.approx(10.0)


def test_estimated_travel_never_outlasts_the_arrival_timeout():
    # A recorded leg that outlived the timeout it stands in for would let a
    # rehearsal pass where the real run would have given up.
    assert estimated_travel_sec(500.0, 0.0, 0.5, 0.5, 45.0) == pytest.approx(45.0)


def test_estimated_travel_has_a_floor():
    # A zero-length hop still has to yield to the executor before arriving.
    assert estimated_travel_sec(0.0, 0.0, 0.5, 0.5, 45.0) == pytest.approx(1.0)


def test_estimated_travel_survives_zero_speeds():
    assert estimated_travel_sec(4.0, 1.0, 0.0, 0.0, 45.0) == pytest.approx(1.0)


def test_default_backend_is_not_record_only():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = RobotGoalBridge()
    try:
        assert node.backend == 'dry_run'
        assert node.record_only is False
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_journal_appends_one_json_object_per_line(tmp_path):
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = RobotGoalBridge()
    try:
        journal = tmp_path / 'nested' / 'motion.jsonl'
        node.record_journal_path = str(journal)
        node.append_journal({'event': 'withheld_command', 'seq': 1})
        node.append_journal({'event': 'assumed_arrival', 'seq': 1})

        lines = journal.read_text().splitlines()
        assert [json.loads(line)['event'] for line in lines] == [
            'withheld_command',
            'assumed_arrival',
        ]
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_journal_failure_does_not_take_the_mission_down():
    # The journal is a record of the run, not part of it. A full disk or a
    # bad path must not stop the robot half from being exercised.
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = RobotGoalBridge()
    try:
        node.record_journal_path = '/proc/cannot/write/here.jsonl'
        node.append_journal({'event': 'withheld_command'})
    finally:
        node.destroy_node()
        rclpy.shutdown()
