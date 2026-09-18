import math
import os
from types import SimpleNamespace

import numpy as np
from nav_msgs.msg import OccupancyGrid
import rclpy
from sensor_msgs_py import point_cloud2
from sensor_msgs.msg import PointField
from std_msgs.msg import Bool, Header

from defect_detection.field.infrastructure_planner import (
    InfrastructurePlanner,
)
from defect_detection.field.mission_manager import (
    AWAITING_UPLOAD,
    EXPLORING,
    RETURNING,
    SCANNING,
    MissionManager,
)
from defect_detection.field.pointcloud_to_occupancy import (
    FREE,
    OCCUPIED,
    UNKNOWN,
    PointCloudToOccupancy,
)
from defect_detection.field.scan_planner import ScanPlanner
from defect_detection.field.spot_depth_capture import (
    build_depth_scales,
    camera_index,
    camera_name_from_source,
    clip_rays_to_band,
    deproject,
    free_ray_endpoints,
    gate_obstacle_height,
    select_depth_sources,
    transform_points,
)
from defect_detection.field.spot_depth_cloud import (
    pose_matrix,
    rotation_matrix,
)


def approx(value, tolerance=1e-3):
    """Tiny stand-in for pytest.approx, so the geometry reads as equations."""
    class Approx:
        def __eq__(self, other):
            return abs(float(other) - value) <= tolerance

        def __repr__(self):
            return f'~{value}'
    return Approx()


def make_cloud(points):
    header = Header()
    header.frame_id = 'map'
    return point_cloud2.create_cloud_xyz32(
        header,
        np.asarray(points, dtype=np.float32),
    )


def make_grid(array, resolution=1.0, origin=(0.0, 0.0)):
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    height, width = array.shape
    grid.info.width = width
    grid.info.height = height
    grid.info.resolution = resolution
    grid.info.origin.position.x = float(origin[0])
    grid.info.origin.position.y = float(origin[1])
    grid.info.origin.orientation.w = 1.0
    grid.data = array.reshape(-1).astype(int).tolist()
    return grid


def grid_value_at(message, x, y):
    info = message.info
    cell_x = int((x - info.origin.position.x) / info.resolution)
    cell_y = int((y - info.origin.position.y) / info.resolution)
    return message.data[cell_y * info.width + cell_x]


# ---- occupancy grid ----------------------------------------------------


def test_occupancy_accumulation_keeps_walls_from_earlier_stations():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = PointCloudToOccupancy()
    try:
        node.use_tf_scan_origin = False
        published = []
        node.publisher = SimpleNamespace(publish=published.append)
        wall_one = [(2.0, y / 10.0, 0.5) for y in range(-10, 11)]
        node.cloud_callback(make_cloud(wall_one))
        assert len(published) == 1
        assert grid_value_at(published[0], 2.0, 0.0) == OCCUPIED

        node.scan_origin_x = 6.0
        node.source.last_update = 0.0
        wall_two = [(8.0, y / 10.0, 0.5) for y in range(-10, 11)]
        node.cloud_callback(make_cloud(wall_two))
        assert len(published) == 2

        merged = published[1]
        assert grid_value_at(merged, 8.0, 0.0) == OCCUPIED
        assert grid_value_at(merged, 2.0, 0.0) == OCCUPIED
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_a_later_ray_does_not_erase_an_earlier_wall():
    """A ray reaching past a known wall must not punch a hole through it."""
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = PointCloudToOccupancy()
    try:
        node.use_tf_scan_origin = False
        published = []
        node.publisher = SimpleNamespace(publish=published.append)

        node.cloud_callback(
            make_cloud([(2.0, y / 10.0, 0.5) for y in range(-10, 11)]),
        )
        assert grid_value_at(published[-1], 2.0, 0.0) == OCCUPIED

        node.source.last_update = 0.0
        node.cloud_callback(
            make_cloud([(4.0, y / 10.0, 0.5) for y in range(-3, 4)]),
        )
        merged = published[-1]
        assert grid_value_at(merged, 2.0, 0.0) == OCCUPIED
        assert grid_value_at(merged, 4.0, 0.0) == OCCUPIED
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_an_observation_clears_unknown_so_it_stops_being_a_frontier():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = PointCloudToOccupancy()
    try:
        node.use_tf_scan_origin = False
        published = []
        node.publisher = SimpleNamespace(publish=published.append)
        node.cloud_callback(
            make_cloud([(3.0, y / 10.0, 0.5) for y in range(-5, 6)]),
        )
        merged = published[-1]
        assert grid_value_at(merged, 1.5, 0.0) == FREE
        assert grid_value_at(merged, 1.5, 0.0) != UNKNOWN
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_decimation_respects_the_point_budget():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = PointCloudToOccupancy()
    try:
        node.source.max_points = 50
        # Spread across the sensor's trusted range, not past it: anything
        # beyond max_range is dropped before the budget is applied.
        far = node.source.max_range
        points = np.column_stack(
            [
                np.linspace(0.5, far, 5000),
                np.zeros(5000),
                np.full(5000, 0.5),
            ]
        )
        kept = node.filter_points(points, 0.0, 0.0, node.source.max_points)
        assert len(kept) <= node.source.max_points
        # Uniform stride, so the thinned scan still spans the whole view
        # rather than mapping only the nearest slice of it.
        assert kept[0][0] < 1.0
        assert kept[-1][0] > far - 1.0
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ---- frontier exploration ----------------------------------------------


def two_cluster_grid():
    """A map with a near frontier column (x=10) and a far one (x=25)."""
    width, height = 30, 7
    data = np.full((height, width), UNKNOWN, dtype=int)
    data[:, 0:11] = FREE   # known free region; x=10 borders the unknown east
    data[:, 25] = FREE     # a far free column, unknown on both sides
    return make_grid(data)


def test_frontier_prefers_the_near_cluster_over_a_far_one():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = InfrastructurePlanner()
    try:
        node.exploration_radius = 100.0
        node.min_frontier_cluster_cells = 4
        node.home = (5.0, 3.0)
        goal = node.select_frontier(two_cluster_grid(), 5.0, 3.0)
        assert goal is not None
        # Both clusters hold seven cells, so the closer one wins on utility.
        assert goal[0] < 15.0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_frontier_respects_the_exploration_radius():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = InfrastructurePlanner()
    try:
        node.min_frontier_cluster_cells = 4
        node.home = (27.0, 3.0)
        # From a home by the far column, a tight radius hides the near one.
        node.exploration_radius = 6.0
        goal = node.select_frontier(two_cluster_grid(), 27.0, 3.0)
        assert goal is not None
        assert goal[0] > 20.0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_frontier_returns_none_on_a_fully_known_map():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = InfrastructurePlanner()
    try:
        node.home = (1.0, 1.0)
        data = np.full((5, 5), FREE, dtype=int)
        assert node.select_frontier(make_grid(data), 1.0, 1.0) is None
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_planner_stops_exploring_when_the_mission_manager_says_so():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = InfrastructurePlanner()
    try:
        assert node.allow_exploration

        node.allow_exploration_callback(Bool(data=False))
        assert not node.allow_exploration
        # plan_tick must return before touching TF or the map.
        node.latest_map = None
        node.plan_tick()

        node.allow_exploration_callback(Bool(data=True))
        assert node.allow_exploration
    finally:
        node.destroy_node()
        rclpy.shutdown()


def stuck_planner(node):
    """A planner that has walked east and then stopped dead at x=4."""
    node.stuck_sec = 10.0
    node.backtrack_after_strikes = 2
    node.backtrack_distance = 3.0
    for x in (0.0, 1.0, 2.0, 3.0, 4.0):
        node.record_trail((x, 0.0, 0.0))
    node.frontier_xy = (6.0, 0.0)
    node.progress_anchor = (4.0, 0.0, 0.0)
    return (4.0, 0.0, 0.0)


def test_planner_retraces_its_breadcrumbs_after_repeated_no_progress():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = InfrastructurePlanner()
    try:
        robot = stuck_planner(node)

        # First bout of no progress: drop the frontier and try another one.
        node.check_progress(robot, 20.0)
        assert node.stuck_strikes == 1
        assert not node.backtrack_queue

        # Still stuck a second time: walk back down the trail instead.
        node.frontier_xy = (6.0, 1.0)
        node.progress_anchor = (4.0, 0.0, 20.0)
        node.check_progress(robot, 40.0)
        assert node.stuck_strikes == 2
        assert node.backtrack_queue
        # Newest breadcrumb first, and only as far back as 3 m of trail.
        assert [node.trail[i] for i in node.backtrack_queue] == [
            (3.0, 0.0),
            (2.0, 0.0),
            (1.0, 0.0),
        ]

        # Arriving at a breadcrumb drops the stretch of trail beyond it: that
        # is the ground that led into whatever the robot is stuck on.
        node.backtrack_tick((3.0, 0.0, 0.0), 42.0)
        assert list(node.trail) == [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0)]

        # Back at the last breadcrumb of the escape, exploration resumes.
        node.backtrack_tick((2.0, 0.0, 0.0), 44.0)
        node.backtrack_tick((1.0, 0.0, 0.0), 46.0)
        assert not node.backtrack_queue
        assert node.stuck_strikes == 0
        assert node.frontier_xy is None
        # The frontier it could not reach stays out of bounds for a while.
        assert any(abs(a[0] - 6.0) < 1e-6 for a in node.avoided)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_planner_gives_up_retracing_when_the_way_back_is_blocked_too():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = InfrastructurePlanner()
    try:
        robot = stuck_planner(node)
        node.backtrack_timeout = 40.0
        node.begin_backtrack(robot, 0.0)
        assert node.backtrack_queue

        # Never got anywhere near the breadcrumb it was walking to.
        node.backtrack_tick(robot, 41.0)
        assert not node.backtrack_queue
        assert node.stuck_strikes == 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_planner_forgets_stuck_strikes_once_it_walks_clear():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = InfrastructurePlanner()
    try:
        robot = stuck_planner(node)
        node.check_progress(robot, 20.0)
        assert node.stuck_strikes == 1

        # A dead end left behind is not evidence about the next one.
        node.check_progress((4.0 + node.stuck_reset_distance, 0.0, 0.0), 25.0)
        assert node.stuck_strikes == 0
        assert node.last_strike_xy is None
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ---- short-range (onboard depth) frontier selection ---------------------


def two_room_map():
    """Two mapped rooms split by a wall, joined only by a doorway at the top.

    The far room is close in a straight line and a long way on foot, which is
    the case a short-range sensor runs into constantly: the map is a tube
    along wherever the robot has walked, so a straight line to a frontier
    crosses ground nothing ever saw.
    """
    data = np.full((60, 60), UNKNOWN, dtype=int)
    data[5:55, 5:25] = FREE
    data[5:55, 30:55] = FREE
    data[5:55, 25:30] = OCCUPIED
    data[50:55, 25:30] = FREE  # doorway
    return make_grid(data, resolution=0.2)


def short_range_planner(node, **overrides):
    node.use_travel_distance = True
    node.max_goal_travel = 0.0
    node.travel_grid_resolution = 0.2
    node.exploration_radius = 0.0
    node.min_frontier_distance = 0.5
    node.min_frontier_cluster_cells = 3
    node.travel_decay = 8.0
    for key, value in overrides.items():
        setattr(node, key, value)
    return node


def test_frontier_goals_respect_the_travel_cap():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = InfrastructurePlanner()
    try:
        data = np.full((80, 80), UNKNOWN, dtype=int)
        data[5:75, 5:75] = FREE
        grid = make_grid(data, resolution=0.2)
        short_range_planner(node, max_goal_travel=4.0, home=(2.0, 2.0))

        picked = node.select_frontier(grid, 2.0, 2.0)
        assert picked is not None, 'a capped planner must still find a goal'
        # Straight-line distance can only be shorter than the walk, so this
        # is a sound lower bound on the cap being honoured.
        assert math.hypot(picked[0] - 2.0, picked[1] - 2.0) <= 4.0 + 1e-6
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_frontier_goals_stay_on_the_reachable_side_of_a_wall():
    """A sealed wall makes the far room unreachable, not merely distant."""
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = InfrastructurePlanner()
    try:
        data = np.full((40, 60), UNKNOWN, dtype=int)
        data[5:35, 5:25] = FREE
        data[5:35, 25:27] = OCCUPIED  # no doorway
        data[5:35, 27:55] = FREE
        grid = make_grid(data, resolution=0.2)
        short_range_planner(node, home=(2.0, 3.0))

        picked = node.select_frontier(grid, 2.0, 3.0)
        assert picked is not None
        # The wall starts at x = 5.0 m; everything past it is unreachable.
        assert picked[0] < 5.0, picked
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_frontier_travel_scoring_differs_from_straight_line():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = InfrastructurePlanner()
    try:
        grid = two_room_map()
        short_range_planner(node, home=(3.0, 3.0))

        node.use_travel_distance = False
        straight = node.select_frontier(grid, 3.0, 3.0)
        node.use_travel_distance = True
        travel = node.select_frontier(grid, 3.0, 3.0)

        assert straight is not None and travel is not None
        # Travel scoring heads for the nearest reachable frontier instead of
        # whatever looks big and close as the crow flies.
        assert travel != straight
        assert math.hypot(travel[0] - 3.0, travel[1] - 3.0) <= \
            math.hypot(straight[0] - 3.0, straight[1] - 3.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_frontier_cluster_is_not_rejected_when_the_robot_stands_on_it():
    """The robot usually starts pressed against the frontier ring.

    The nearest cells of that ring fail min_frontier_distance; the cluster
    still has to yield a goal further round it, or exploration stalls on the
    first tick.
    """
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = InfrastructurePlanner()
    try:
        data = np.full((40, 40), UNKNOWN, dtype=int)
        data[15:25, 15:25] = FREE  # a 2m x 2m mapped patch
        grid = make_grid(data, resolution=0.2)
        short_range_planner(node, max_goal_travel=8.0, home=(4.0, 4.0))

        picked = node.select_frontier(grid, 4.0, 4.0)
        assert picked is not None, 'exploration must not stall here'
        assert math.hypot(picked[0] - 4.0, picked[1] - 4.0) >= 0.5 - 1e-6
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ---- onboard depth cloud ------------------------------------------------

# Spot's own depth-camera geometry, checked against known ground truth
# rather than against a robot: this machine has no SDK and no Spot, and the
# failure modes here (a flipped y axis, a 1000 vs 999 depth scale) are all
# ones that still leave the cloud looking plausible.

DEPTH_IMAGE_TYPE = 2   # image_pb2.ImageSource.IMAGE_TYPE_DEPTH
VISUAL_IMAGE_TYPE = 1  # image_pb2.ImageSource.IMAGE_TYPE_VISUAL

# Roughly Spot's stereo pairs: 424x240 with a centred principal point.
FX = FY = 200.0
CX, CY = 212.0, 120.0


def fake_source(name, image_type=DEPTH_IMAGE_TYPE, depth_scale=999.0):
    return SimpleNamespace(
        name=name, image_type=image_type, depth_scale=depth_scale
    )


def spot_sources():
    """What a Spot with an arm advertises, in the order it happens to list."""
    return [
        fake_source('frontleft_depth'),
        fake_source('frontright_depth'),
        fake_source('left_depth'),
        fake_source('right_depth'),
        fake_source('back_depth'),
        fake_source('hand_depth'),
        # Registered into the fisheye camera, and with no depth scale of
        # its own - the trap this code has to avoid.
        fake_source('frontleft_depth_in_visual_frame', depth_scale=0.0),
        fake_source('back_fisheye_image', VISUAL_IMAGE_TYPE, 0.0),
    ]


def depth_image(pixels):
    """A depth image in metres with only the listed (row, col) filled in."""
    image = np.zeros((240, 424), dtype=np.float32)
    for (row, col), metres in pixels.items():
        image[row, col] = metres
    return image


def camera_pose(yaw_rad, position=(0.0, 0.0, 0.0)):
    """Body pose of a camera looking along ``yaw_rad``, in optical convention.

    Optical axes are +x right, +y down, +z forward; the body's are +x
    forward, +y left, +z up. If this mapping is wrong the ground still
    looks like a plane, which is exactly why it is asserted.
    """
    optical_to_body = np.array(
        [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]
    )
    cos_yaw, sin_yaw = math.cos(yaw_rad), math.sin(yaw_rad)
    turn = np.array([
        [cos_yaw, -sin_yaw, 0.0],
        [sin_yaw, cos_yaw, 0.0],
        [0.0, 0.0, 1.0],
    ])
    matrix = np.eye(4)
    matrix[:3, :3] = turn @ optical_to_body
    matrix[:3, 3] = position
    return matrix


def test_rotation_matrix_is_rigid_and_normalizes():
    assert np.allclose(rotation_matrix(1.0, 0.0, 0.0, 0.0), np.eye(3))
    # An unnormalized quaternion must not scale the cloud.
    assert np.allclose(rotation_matrix(2.0, 0.0, 0.0, 0.0), np.eye(3))
    # A degenerate quaternion falls back to identity rather than dividing by
    # zero and poisoning the whole map with NaNs.
    assert np.allclose(rotation_matrix(0.0, 0.0, 0.0, 0.0), np.eye(3))

    quarter = math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4)
    turned = transform_points(
        np.array([[1.0, 0.0, 0.0]]),
        pose_matrix(
            SimpleNamespace(w=quarter[0], x=quarter[1],
                            y=quarter[2], z=quarter[3]),
            SimpleNamespace(x=0.0, y=0.0, z=0.0),
        ),
    )
    assert np.allclose(turned, [[0.0, 1.0, 0.0]], atol=1e-6)


def test_transform_points_preserves_shape_and_distance():
    points = np.array([[1.0, 2.0, 3.0], [-1.0, 0.5, 2.0]])
    matrix = pose_matrix(
        SimpleNamespace(w=math.cos(0.3), x=0.0, y=math.sin(0.3), z=0.0),
        SimpleNamespace(x=5.0, y=-2.0, z=1.0),
    )
    moved = transform_points(points, matrix)

    assert moved.shape == points.shape
    assert math.isclose(
        float(np.linalg.norm(points[0] - points[1])),
        float(np.linalg.norm(moved[0] - moved[1])),
        rel_tol=1e-6,
    )
    # An empty cloud is a normal tick when every return was out of range.
    assert transform_points(np.zeros((0, 3)), matrix).shape == (0, 3)


def test_deprojection_matches_pinhole_geometry():
    # The principal point must land dead ahead at exactly its own range.
    centre = deproject(
        depth_image({(int(CY), int(CX)): 2.0}), FX, FY, CX, CY, 0.3, 4.0
    )
    assert np.allclose(centre, [[0.0, 0.0, 2.0]], atol=1e-6)

    # A pixel n to the right and m down is n*z/fx right and m*z/fy DOWN.
    # A sign error on y flips the whole map vertically.
    offset = deproject(
        depth_image({(int(CY) + 30, int(CX) + 40): 2.0}),
        FX, FY, CX, CY, 0.3, 4.0,
    )
    assert np.allclose(
        offset, [[40 * 2.0 / FX, 30 * 2.0 / FY, 2.0]], atol=1e-5
    )


def test_deprojection_drops_returns_outside_the_stereo_band():
    # 0.1 m is the robot's own feet; 9 m is past where the stereo pairs
    # return anything but noise. Only the middle reading is real.
    points = deproject(
        depth_image({(10, 10): 0.1, (11, 11): 2.0, (12, 12): 9.0}),
        FX, FY, CX, CY, 0.3, 4.0,
    )
    assert len(points) == 1
    assert math.isclose(float(points[0, 2]), 2.0, rel_tol=1e-6)


def test_decimation_thins_the_cloud_without_narrowing_the_view():
    # Decimation scales the intrinsics with the stride, so a wall keeps its
    # full extent instead of shrinking towards the principal point.
    wall = np.full((240, 424), 2.0, dtype=np.float32)
    full = deproject(wall, FX, FY, CX, CY, 0.3, 4.0)
    thinned = deproject(wall, FX, FY, CX, CY, 0.3, 4.0, decimate=2)

    assert len(thinned) == len(full) // 4
    assert np.allclose(full.min(axis=0), thinned.min(axis=0), atol=0.02)
    assert np.allclose(full.max(axis=0), thinned.max(axis=0), atol=0.02)


def test_cameras_fuse_into_a_ring_around_the_body():
    # Three cameras at 0/90/180 degrees, each two metres from a wall. Wrong
    # extrinsics show up here as a smeared ring or a wrong bearing.
    pixel = deproject(
        depth_image({(int(CY), int(CX)): 2.0}), FX, FY, CX, CY, 0.3, 4.0
    )
    for yaw_deg in (0.0, 90.0, 180.0):
        point = transform_points(
            pixel, camera_pose(math.radians(yaw_deg))
        )[0]
        bearing = math.degrees(math.atan2(point[1], point[0]))
        assert math.isclose(
            float(np.linalg.norm(point)), 2.0, abs_tol=1e-4
        )
        assert math.isclose(
            (bearing - yaw_deg + 180.0) % 360.0 - 180.0, 0.0, abs_tol=0.1
        )
        # vision/body z is up, so a level camera puts the wall at z = 0.
        assert math.isclose(float(point[2]), 0.0, abs_tol=1e-4)


def test_depth_sources_are_discovered_rather_than_hardcoded():
    chosen = [
        source.name
        for source in select_depth_sources(spot_sources(), DEPTH_IMAGE_TYPE)
    ]
    # An arm camera is picked up without a config change...
    assert 'hand_depth' in chosen
    # ...the visual-frame reprojection is skipped, because it carries no
    # depth scale and a smaller valid region...
    assert 'frontleft_depth_in_visual_frame' not in chosen
    # ...and a fisheye is not a depth camera.
    assert 'back_fisheye_image' not in chosen
    assert len(chosen) == 6

    # A filter accepts either spelling, because both turn up in configs.
    assert [
        source.name for source in select_depth_sources(
            spot_sources(), DEPTH_IMAGE_TYPE, ['back', 'left_depth']
        )
    ] == ['back_depth', 'left_depth']


def test_depth_scale_is_inherited_rather_than_assumed():
    scales = build_depth_scales(spot_sources())
    # 999 counts per metre, not 1000. Assuming 1000 reads every range about
    # 0.1% long, and nothing about the cloud looks wrong.
    assert scales['frontleft'] == 999.0
    # The visual-frame source declares no scale, so it inherits its
    # sibling's rather than silently defaulting.
    assert camera_name_from_source(
        'frontleft_depth_in_visual_frame'
    ) == 'frontleft'


def test_camera_index_is_stable_across_runs():
    cameras = ['back', 'frontleft', 'frontright', 'hand', 'left', 'right']
    indices = {name: camera_index(name, cameras) for name in cameras}
    # Colouring a cloud by source is only a useful extrinsics check if the
    # same camera gets the same colour every run.
    assert indices['frontleft'] == 0
    assert indices['back'] == 4
    # An unlisted camera is numbered after the body cameras, not folded in.
    assert indices['hand'] == 5
    assert len(set(indices.values())) == len(cameras)


# ---- open ground --------------------------------------------------------

# An open site is the hard case for a 4 m sensor: almost every pixel sees
# nothing, and the few things there are lie on the ground. Both halves of
# that break a naive depth map, so both are pinned down here.

GROUND_Z = -0.52          # ground, relative to a standing body at z = 0
SENSOR_ORIGIN = (0.0, 0.0, 0.0)
# The shipped obstacle band, so the tests fail when the defaults drift.
BAND = {'min_height': 0.06, 'max_height': 2.0, 'slope_tolerance': 0.06}


def ray_cloud(points):
    """A cloud carrying the ``ray`` flag: 0 = seen, 1 = saw nothing."""
    header = Header()
    header.frame_id = 'map'
    fields = [
        PointField(name=name, offset=4 * index,
                   datatype=PointField.FLOAT32, count=1)
        for index, name in enumerate(('x', 'y', 'z', 'ray'))
    ]
    return point_cloud2.create_cloud(
        header, fields, np.asarray(points, dtype=np.float32)
    )


def test_empty_view_still_reports_where_it_looked():
    """A camera seeing nothing must still say the space in front is empty.

    Without this the open case is silently fatal: no returns means no rays,
    which means no cell is ever marked free, which means no frontier cells
    and no open cells to scan from. The map stays unknown and the robot
    never moves.
    """
    empty = np.zeros((240, 424), dtype=np.float32)

    assert len(deproject(empty, FX, FY, CX, CY, 0.5, 4.0)) == 0

    rays = free_ray_endpoints(empty, FX, FY, CX, CY, 4.0, decimate=8)
    assert len(rays) > 0
    # Every endpoint sits on the sensing horizon, not at some arbitrary
    # depth: the ray is a statement about range, so its length is the range.
    assert np.allclose(np.linalg.norm(rays, axis=1), 4.0, atol=1e-4)
    # And they fan across the view rather than bunching at the centre.
    assert rays[:, 0].min() < -1.0 and rays[:, 0].max() > 1.0


def test_returns_beyond_the_stereo_range_read_as_empty_not_solid():
    """A 9 m wall is out of range, so the column is clear - not blocked."""
    far = np.full((240, 424), 9.0, dtype=np.float32)
    assert len(deproject(far, FX, FY, CX, CY, 0.5, 4.0)) == 0
    assert len(free_ray_endpoints(far, FX, FY, CX, CY, 4.0, decimate=8)) > 0


def test_free_rays_stop_where_they_leave_the_mapped_slice():
    """Clearing is only true while the ray is inside the height band.

    A ray angled up flies over obstacles; one angled down at open ground
    leaves through the floor where the ground is. Clearing the whole length
    of either would erase structure that is really there, so each is cut at
    the crossing.
    """
    origin = np.array([0.0, 0.0, 0.5])
    diagonal = 4.0 / math.sqrt(2.0)
    ends = np.array([
        [diagonal, 0.0, 0.5 + diagonal],   # 45 degrees up
        [diagonal, 0.0, 0.5 - diagonal],   # 45 degrees down
        [4.0, 0.0, 0.5],                   # level
    ])
    clipped = clip_rays_to_band(origin, ends, min_z=0.08, max_z=2.0)

    # Up: cut where it passes 2.0 m, i.e. after 1.5 m of climb.
    assert clipped[0][2] == approx(2.0)
    assert clipped[0][0] == approx(1.5, 0.01)
    # Down: cut at the floor of the band, 0.42 m below the camera.
    assert clipped[1][2] == approx(0.08)
    assert clipped[1][0] == approx(0.42, 0.01)
    # Level: never leaves the band, so the whole 4 m is trusted.
    assert clipped[2][0] == approx(4.0)


def test_low_clutter_is_mapped_and_flat_ground_is_not():
    """On an open site the only obstacles are low, so the floor must be low.

    Ground sits 0.52 m below the body. A band measured from the body with a
    0.4 m skirt clears the ground by only 0.12 m, which quietly deletes
    every kerb, pallet and cable coil - on open ground, everything there is.
    """
    points = np.array([
        [1.0, 0.0, GROUND_Z],          # flat ground at 1 m
        [3.0, 0.0, GROUND_Z],          # flat ground at 3 m
        [1.0, 0.0, GROUND_Z + 0.15],   # a 15 cm kerb, close in
        [1.0, 0.0, GROUND_Z + 1.00],   # a 1 m post
        [1.0, 0.0, GROUND_Z + 2.50],   # an overhead gantry, above the slice
    ])
    kept = gate_obstacle_height(points, SENSOR_ORIGIN, GROUND_Z, **BAND)
    heights = sorted(round(float(z) - GROUND_Z, 2) for z in kept[:, 2])
    assert heights == [0.15, 1.0]


def test_low_clutter_far_away_is_picked_up_as_the_robot_closes_on_it():
    """The floor rises with range, so low things resolve late. That is a
    real limit, not a bug: at 3 m a 15 cm kerb and a 3 degree downslope are
    the same height, and calling the slope a wall is the worse mistake."""
    kerb = np.array([[3.0, 0.0, GROUND_Z + 0.15]])
    assert len(gate_obstacle_height(
        kerb, SENSOR_ORIGIN, GROUND_Z, **BAND)) == 0

    closer = np.array([[1.0, 0.0, GROUND_Z + 0.15]])
    assert len(gate_obstacle_height(
        closer, SENSOR_ORIGIN, GROUND_Z, **BAND)) == 1


def test_far_ground_on_a_slope_does_not_become_a_wall():
    """The floor of the band opens out with range, or slopes read as walls.

    A 4 degree downgrade lifts the ground 21 cm above the plane through the
    robot's feet by 3 m out. With a fixed floor that whole ring of ground
    becomes an obstacle, the robot is boxed in, and exploration stops with
    nowhere left to go.
    """
    grade = 0.07  # about 4 degrees
    sloped_ground = np.array([
        [reach, 0.0, GROUND_Z + grade * reach] for reach in (1.0, 2.0, 3.0)
    ])
    assert len(gate_obstacle_height(
        sloped_ground, SENSOR_ORIGIN, GROUND_Z, **BAND)) == 0

    # A real obstacle at the same range is still seen: the allowance tracks
    # the ground, it does not blind the sensor.
    post = np.array([[3.0, 0.0, GROUND_Z + 0.9]])
    assert len(gate_obstacle_height(
        post, SENSOR_ORIGIN, GROUND_Z, **BAND)) == 1


def test_free_rays_open_up_the_map_that_obstacles_alone_leave_unknown():
    """An empty field must produce free cells, not an empty map.

    Free cells are what the frontier planner explores towards and what the
    scan planner measures openness with, so "no free cells" and "the robot
    does nothing" are the same statement.
    """
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = PointCloudToOccupancy()
    try:
        node.use_tf_scan_origin = False
        published = []
        node.publisher = SimpleNamespace(publish=published.append)
        # Nothing in range in any direction: four rays that saw emptiness.
        node.cloud_callback(ray_cloud([
            [4.0, 0.0, 0.0, 1.0],
            [-4.0, 0.0, 0.0, 1.0],
            [0.0, 4.0, 0.0, 1.0],
            [0.0, -4.0, 0.0, 1.0],
        ]))

        assert len(published) == 1
        assert node.grid is not None
        assert (node.grid == FREE).sum() > 0
        # Nothing was seen, so nothing may be marked as an obstacle.
        assert (node.grid == OCCUPIED).sum() == 0
        assert grid_value_at(published[0], 2.0, 0.0) == FREE
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_a_free_ray_never_erases_an_obstacle_another_ray_found():
    """Clearing must not undo mapping, or clutter flickers in and out."""
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = PointCloudToOccupancy()
    try:
        node.use_tf_scan_origin = False
        node.publisher = SimpleNamespace(publish=lambda message: None)
        # One ray sees a post at 2 m; a neighbouring ray skims past it and
        # reports 4 m of nothing along nearly the same bearing.
        node.cloud_callback(ray_cloud([[2.0, 0.0, 0.0, 0.0]]))
        assert node.grid[node.world_to_cell(2.0, 0.0)[1],
                         node.world_to_cell(2.0, 0.0)[0]] == OCCUPIED

        node.source.last_update = 0.0
        node.cloud_callback(ray_cloud([[4.0, 0.0, 0.0, 1.0]]))
        assert node.grid[node.world_to_cell(2.0, 0.0)[1],
                         node.world_to_cell(2.0, 0.0)[0]] == OCCUPIED
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_a_cloud_without_the_ray_field_is_all_obstacles():
    """The flag is optional: a sensor that cannot tell us is taken at face
    value, which is what keeps the simulator's world cloud working."""
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = PointCloudToOccupancy()
    try:
        node.use_tf_scan_origin = False
        node.publisher = SimpleNamespace(publish=lambda message: None)
        node.cloud_callback(make_cloud([(2.0, 0.0, 0.5)]))
        cell = node.world_to_cell(2.0, 0.0)
        assert node.grid[cell[1], cell[0]] == OCCUPIED
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ---- scan vantage selection --------------------------------------------


def disable_overlap_gate(node):
    """Turn off the shared-landmark gate for tests about other behaviour."""
    node.min_shared_view_fraction = 0.0
    node.min_shared_landmark_extent = 0.0
    node.min_shared_landmark_spread = 0.0
    node.min_shared_bearing_sectors = 0


def test_scan_stations_are_open_central_and_separated():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = ScanPlanner()
    try:
        node.max_scan_stations = 2
        node.min_scan_separation = 5.0
        node.min_openness = 0.4
        node.openness_radius = 1.5
        node.centrality_scale = 8.0
        # This test is about openness, centrality and spacing; the overlap
        # gate has its own tests below and would otherwise relax the spacing
        # floor it asserts on.
        disable_overlap_gate(node)

        width, height = 24, 24
        data = np.full((height, width), FREE, dtype=int)
        data[11:13, 11:13] = OCCUPIED  # a compact structure to inspect
        grid = make_grid(data)

        stations = node.select_scan_stations(grid)
        assert 1 <= len(stations) <= 2
        for x, y, _ in stations:
            # Stations sit on free space, never on the structure itself.
            assert grid_value_at(grid, x, y) == FREE
        if len(stations) == 2:
            (x0, y0, _), (x1, y1, _) = stations
            assert math.hypot(x0 - x1, y0 - y1) >= node.min_scan_separation
    finally:
        node.destroy_node()
        rclpy.shutdown()


def corridor_map():
    """A 12 m x 65 m corridor with walls both sides and pillars down it.

    Structure on three sides of any vantage, so the shared-landmark gate is
    satisfiable and the interesting constraint is the travel cap.
    """
    height, width = 24, 130
    data = np.full((height, width), FREE, dtype=int)
    data[0:3, :] = OCCUPIED
    data[height - 3:, :] = OCCUPIED
    for x in range(10, width, 24):
        data[10:14, x:x + 3] = OCCUPIED
    return make_grid(data, resolution=0.5)


def test_scan_stations_stay_within_the_travel_cap():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = ScanPlanner()
    try:
        node.max_scan_stations = 5
        node.min_scan_separation = 4.0
        node.max_leg_travel = 6.0
        node.min_openness = 0.5
        node.openness_radius = 1.5
        node.centrality_scale = 40.0
        node.robot_position = lambda: (3.0, 6.0)

        stations = node.select_scan_stations(corridor_map())
        assert len(stations) >= 2, 'the corridor should support a chain'
        # Every leg is inside the cap, measured as walking distance.
        for report in node.station_overlaps:
            assert report['travel_m'] <= node.max_leg_travel + 1e-6
        # And straight-line spacing can never exceed the walking distance.
        previous = (3.0, 6.0)
        for x, y, _ in stations:
            assert math.hypot(x - previous[0], y - previous[1]) <= \
                node.max_leg_travel + 1e-6
            previous = (x, y)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_consecutive_scan_stations_share_landmarks():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = ScanPlanner()
    try:
        node.max_scan_stations = 4
        node.min_scan_separation = 8.0
        node.max_leg_travel = 20.0
        node.min_openness = 0.5
        node.openness_radius = 1.5
        node.centrality_scale = 40.0
        node.robot_position = lambda: (3.0, 6.0)

        stations = node.select_scan_stations(corridor_map())
        assert len(stations) >= 2, 'the corridor should support a chain'
        for report in node.station_overlaps:
            assert report['shared_fraction'] >= node.min_shared_view_fraction
            assert report['shared_extent_m'] >= node.min_shared_landmark_extent
            assert report['shared_spread_m'] >= node.min_shared_landmark_spread
            assert report['shared_sectors'] >= node.min_shared_bearing_sectors
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_scan_chain_stops_rather_than_leaving_an_unregistrable_scan():
    """A lone flat wall cannot constrain a cloud-to-cloud fit.

    Shared structure strung out along one straight line leaves the merge free
    to slide along it, so the chain should stop at the first station instead of
    collecting scans Perspective cannot join.
    """
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = ScanPlanner()
    try:
        node.max_scan_stations = 3
        node.min_scan_separation = 5.0
        node.max_leg_travel = 20.0
        node.min_openness = 0.5
        node.openness_radius = 1.5
        node.centrality_scale = 20.0
        node.robot_position = lambda: (10.0, 3.0)

        data = np.full((40, 40), FREE, dtype=int)
        data[0:2, :] = OCCUPIED
        stations = node.select_scan_stations(make_grid(data, resolution=0.5))
        assert len(stations) == 1, stations
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_scan_stations_are_reachable_on_foot():
    """A vantage behind an unbroken wall is not 5 m away, it is unreachable."""
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = ScanPlanner()
    try:
        node.max_scan_stations = 3
        node.min_scan_separation = 3.0
        node.max_leg_travel = 20.0
        node.min_openness = 0.5
        node.openness_radius = 1.5
        node.centrality_scale = 20.0
        node.robot_position = lambda: (5.0, 10.0)

        data = np.full((40, 40), FREE, dtype=int)
        data[:, 19:21] = OCCUPIED  # dividing wall with no door
        data[0, :] = OCCUPIED
        data[-1, :] = OCCUPIED
        stations = node.select_scan_stations(make_grid(data, resolution=0.5))
        assert stations
        # All on the robot's side of the wall (the wall starts at x = 9.5 m).
        assert all(x < 9.5 for x, _, _ in stations), stations
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_scan_stations_empty_without_structure():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = ScanPlanner()
    try:
        data = np.full((10, 10), FREE, dtype=int)
        assert node.select_scan_stations(make_grid(data)) == []
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_scan_planner_waits_in_scan_until_the_operator_releases_it():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = ScanPlanner()
    try:
        # Human-gated: no auto-skip and no periodic prompt noise in the test.
        node.scan_timeout = 0.0
        node.scan_prompt_period = 0.0
        node.stations = [(1.0, 0.0, 0.0), (5.0, 0.0, 0.0)]

        node.trigger_scan()
        assert node.phase == 'scanning'

        # Parked in SCAN: ticks alone must never advance the robot; only the
        # operator's release (scan_complete) does.
        for _ in range(5):
            node.tick()
        assert node.phase == 'scanning'
        assert len(node.stations) == 2

        node.scan_complete_callback(Bool(data=True))
        assert len(node.stations) == 1
        assert node.phase == 'driving'
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ---- mission lifecycle -------------------------------------------------


def test_mission_manager_scans_before_returning_home():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = MissionManager()
    try:
        node.scan_phase_enabled = True
        node.start_pose = (0.0, 0.0, 0.0)

        node.begin_scanning('excursion limit reached')
        assert node.state == SCANNING

        node.scanning_complete_callback(Bool(data=True))
        assert node.state == RETURNING
        # The wrap-up reason is why exploration ended, not the hand-off.
        assert node.end_reason == 'excursion limit reached'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_mission_manager_retraces_breadcrumbs_in_reverse():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = MissionManager()
    try:
        node.breadcrumb_min_spacing = 1.0
        node.start_pose = (0.0, 0.0, 0.0)
        for station in [(3.0, 0.0, 0.0), (6.0, 0.0, 0.0), (9.0, 0.0, 0.0)]:
            node.record_station(station)
        assert len(node.breadcrumbs) == 3

        node.begin_return('test')
        assert node.state == RETURNING
        assert [round(x, 1) for x, _, _ in node.return_queue] == [
            9.0,
            6.0,
            3.0,
            0.0,
        ]
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_mission_manager_ends_exploration_on_excursion_limit():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = MissionManager()
    try:
        node.start_pose = (0.0, 0.0, 0.0)
        node.max_excursion = 10.0
        node.max_stations = 0
        node.mission_duration = 0.0

        assert node.end_condition((5.0, 0.0, 0.0)) is None
        reason = node.end_condition((11.0, 0.0, 0.0))
        assert reason is not None
        assert 'excursion limit' in reason
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_mission_manager_waits_for_the_e57_upload_before_completing():
    os.environ['ROS_LOG_DIR'] = '/tmp'
    rclpy.init()
    node = MissionManager()
    try:
        node.summary_path = node.summary_path.with_name('test_mission.yaml')
        assert node.state == EXPLORING

        node.start_pose = (0.0, 0.0, 0.0)
        node.begin_return('test')
        node.return_queue = []
        node.return_tick()
        assert node.state == AWAITING_UPLOAD

        node.upload_complete_callback(Bool(data=True))
        assert node.state == 'COMPLETE'
    finally:
        node.destroy_node()
        rclpy.shutdown()
