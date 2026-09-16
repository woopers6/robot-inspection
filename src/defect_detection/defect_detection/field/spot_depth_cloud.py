"""Publish Spot's onboard stereo depth as a single map-frame point cloud.

Spot carries five stereo pairs (front-left, front-right, left, right, back)
that together see 360 degrees around the body. They exist for foot placement
and obstacle avoidance, not for mapping, but they are already mounted,
already calibrated, and already powered - and they are the only depth sensor
this stack has.

What comes out is one PointCloud2 on the map depth topic, expressed in the
mission frame, so ``pointcloud_to_occupancy`` consumes it without knowing
where it came from. The PointCloud2 topic *is* the depth-source seam.

The reach is the thing to keep in mind: roughly 0.3-4 m over a 424x240
projector-assisted stereo pair, not the 5 m+ of a payload depth camera. The
launch layer sizes every range-derived distance in the planners from that;
see defect_detection.launch.xml and scripts/run_field.sh.

Two transforms turn a pixel into a map point, and they come from different
places on purpose:

    spot_frame <- camera   from the image response's own transform snapshot,
                           captured with the pixels it belongs to. This is
                           the fast-moving part: it carries the body's pose
                           at the exact instant of the shot.
    map <- spot_frame      from ROS TF. In the default configuration the two
                           frames are the same, and in any case this is the
                           slow, near-static end of the chain, so reading it
                           a few milliseconds late costs nothing.

Resolving points in ``vision`` rather than ``body`` matters twice over:
``vision`` is gravity-aligned and world-fixed, so z really is up and
successive captures register against each other, and the robot's own motion
is taken from the snapshot instead of from a separately-polled pose.

This node produces no odometry. Localization comes from Spot's
drift-corrected ``vision`` frame, which is its own visual odometry; nothing
here or anywhere else in the stack touches leg kinematics.
"""
import math
import os
import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from defect_detection.field.spot_depth_capture import (
    FALLBACK_DEPTH_SCALE,
    DepthCaptureError,
    build_depth_requests,
    build_depth_scales,
    camera_index,
    camera_name_from_source,
    clip_rays_to_band,
    depth_response_to_free_rays,
    depth_response_to_points,
    gate_obstacle_height,
    select_depth_sources,
    snapshot_frames,
    snapshot_transform,
    transform_points,
)

# Spot's own gravity-aligned, world-fixed frame, and the body frame we fall
# back to if a robot does not offer it.
VISION_FRAME = 'vision'
BODY_FRAME = 'body'


def rotation_matrix(w, x, y, z):
    """3x3 rotation matrix for a (w, x, y, z) quaternion.

    Written out rather than taken from a library so this node depends only
    on the parts of the Spot SDK the rest of the stack already relies on.
    """
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm == 0.0:
        return np.eye(3)
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def pose_matrix(rotation, translation):
    """4x4 rigid transform from a quaternion and a translation."""
    matrix = np.eye(4)
    matrix[:3, :3] = rotation_matrix(
        rotation.w, rotation.x, rotation.y, rotation.z
    )
    matrix[:3, 3] = (translation.x, translation.y, translation.z)
    return matrix


class SpotDepthCloud(Node):
    """Pull Spot's depth images over the SDK and republish them as a cloud.

    Each tick asks the image service for every discovered depth source in a
    single RPC, deprojects each depth image in its own camera frame, moves
    it into the mission frame, and publishes the union as one cloud.
    """

    def __init__(self):
        super().__init__('spot_depth_cloud')

        self.declare_parameter('spot_ip', '')
        self.declare_parameter('spot_username', '')
        self.declare_parameter('spot_password', '')
        # The Jetson rides Spot as a GXP payload, so it can authenticate as
        # itself instead of borrowing a human's login. The payload must be
        # registered *and* authorized in Spot's admin console first; until
        # somebody clicks that, these credentials fail silently.
        self.declare_parameter('spot_payload_guid', '')
        self.declare_parameter('spot_payload_secret', '')
        # Empty means "use every body depth camera the robot advertises",
        # which picks up an arm or an extra payload camera without a config
        # change. Otherwise a filter, by camera ('back') or source name
        # ('back_depth').
        self.declare_parameter('image_sources', [''])
        self.declare_parameter('points_topic', '/depth/points')
        self.declare_parameter('target_frame', 'map')
        # The Spot frame points are resolved into before ROS TF takes over.
        # Keep this gravity-aligned and world-fixed: 'vision' or 'odom'.
        self.declare_parameter('spot_frame', VISION_FRAME)
        # Spot's stereo is usable to about 4 m and the near field is mostly
        # its own feet. Returns outside this band never reach the map.
        self.declare_parameter('min_range_m', 0.5)
        self.declare_parameter('max_range_m', 4.0)
        # Pulling five depth images over gRPC is not free, and the map
        # integrator only consumes a cloud every depth_update_period_sec
        # anyway. 2 Hz keeps the comms link clear for everything else.
        self.declare_parameter('publish_rate_hz', 2.0)
        # Decimation is applied to the depth image, so it saves the
        # deprojection as well as the bandwidth. Five full-density cameras
        # are ~500k points; the occupancy map wants a few tens of thousands.
        self.declare_parameter('decimate', 2)
        self.declare_parameter('max_points_per_cloud', 20000)
        # The slice of the world that becomes obstacles, measured from the
        # GROUND rather than from the body, because on an open site the only
        # things to map are on it. min_height_m has to clear the ground
        # itself and the stereo noise on it, and no more: set it at 0.4 and
        # a pallet, a kerb or a coil of cable is invisible to the map.
        self.declare_parameter('min_height_m', 0.06)
        self.declare_parameter('max_height_m', 2.0)
        # Ground is taken as this far below the body. Spot stands at about
        # 0.52 m; the figure only has to be good enough to put the ground
        # plane at roughly zero.
        self.declare_parameter('standing_height_m', 0.52)
        # Real ground is not a plane, and how wrong the ground plane can
        # be grows with range. Without an allowance, a gentle downslope puts
        # a ring of phantom obstacles around the robot at max range and the
        # frontier planner walls itself in. With too generous an allowance
        # the near field goes blind instead, which is worse: low clutter is
        # exactly what the robot is about to walk into. 0.06 m per metre
        # rejects a 4 degree grade out to 8 m while still seeing a 12 cm
        # kerb at 1 m. Anything lower than the floor is only picked up as
        # the robot closes on it, which it does anyway.
        self.declare_parameter('ground_slope_tolerance', 0.06)
        # Rays that saw nothing. In the open these are most of the image,
        # and they are the only thing that makes free space - and therefore
        # frontiers, and therefore exploration - exist at all.
        self.declare_parameter('publish_free_rays', True)
        # Deliberately coarser than `decimate`: each free ray costs a
        # raytrace in the occupancy integrator, and a thinned fan clears the
        # same ground as a dense one.
        self.declare_parameter('free_ray_decimate', 8)
        self.declare_parameter('max_free_rays_per_cloud', 4000)
        # Tags every point with the index of the camera that saw it. Colour
        # the cloud by intensity in RViz and look straight down: five
        # contiguous sectors forming a ring means the extrinsics are right.
        self.declare_parameter('publish_source_index', True)
        self.declare_parameter('reconnect_interval_sec', 5.0)

        self.spot_ip = self.string_param('spot_ip')
        self.spot_username = self.string_param('spot_username')
        self.spot_password = self.string_param('spot_password')
        self.payload_guid = self.string_param('spot_payload_guid')
        self.payload_secret = self.string_param('spot_payload_secret')
        self.camera_filter = [
            name for name in self.get_parameter(
                'image_sources'
            ).get_parameter_value().string_array_value if name.strip()
        ]
        points_topic = self.string_param('points_topic')
        self.target_frame = self.string_param('target_frame')
        self.spot_frame = self.string_param('spot_frame') or VISION_FRAME
        self.min_range = self.double_param('min_range_m')
        self.max_range = self.double_param('max_range_m')
        publish_rate = self.double_param('publish_rate_hz')
        self.decimate = max(1, self.int_param('decimate'))
        self.max_points = self.int_param('max_points_per_cloud')
        self.min_height = self.double_param('min_height_m')
        self.max_height = self.double_param('max_height_m')
        self.standing_height = self.double_param('standing_height_m')
        self.ground_slope_tolerance = self.double_param(
            'ground_slope_tolerance'
        )
        self.publish_free_rays = self.get_parameter(
            'publish_free_rays'
        ).get_parameter_value().bool_value
        self.free_ray_decimate = max(1, self.int_param('free_ray_decimate'))
        self.max_free_rays = self.int_param('max_free_rays_per_cloud')
        self.publish_source_index = self.get_parameter(
            'publish_source_index'
        ).get_parameter_value().bool_value
        self.reconnect_interval = self.double_param('reconnect_interval_sec')

        if not self.spot_ip:
            raise ValueError(
                'spot_ip must be set to use the onboard depth cameras'
            )
        if self.max_range <= self.min_range:
            raise ValueError('max_range_m must be greater than min_range_m')
        if self.max_height <= self.min_height:
            raise ValueError('max_height_m must be greater than min_height_m')
        if publish_rate <= 0.0:
            raise ValueError('publish_rate_hz must be greater than zero')
        if self.max_points <= 0:
            raise ValueError('max_points_per_cloud must be greater than zero')
        if self.max_free_rays <= 0:
            raise ValueError(
                'max_free_rays_per_cloud must be greater than zero'
            )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(PointCloud2, points_topic, 1)

        self.image_client = None
        self.requests = []
        self.depth_scales = {}
        self.cameras = []
        self.source_cameras = {}
        self.last_connect_attempt = 0.0
        self.timer = self.create_timer(1.0 / publish_rate, self.tick)

        self.get_logger().info(
            f'Spot onboard depth -> {points_topic} in {self.target_frame} '
            f'via {self.spot_frame}; range '
            f'{self.min_range:.1f}-{self.max_range:.1f}m, obstacles '
            f'{self.min_height:.2f}-{self.max_height:.2f}m above ground, '
            f'decimate {self.decimate}, free rays '
            + ('on' if self.publish_free_rays else 'off')
            + f', {publish_rate:.1f}Hz'
        )

    # ---- parameter helpers ---------------------------------------------

    def string_param(self, name):
        return self.get_parameter(name).get_parameter_value().string_value

    def double_param(self, name):
        return self.get_parameter(name).get_parameter_value().double_value

    def int_param(self, name):
        return self.get_parameter(name).get_parameter_value().integer_value

    # ---- Spot connection -----------------------------------------------

    def connect(self):
        try:
            import bosdyn.client
            from bosdyn.api import image_pb2
            from bosdyn.client.image import ImageClient
        except ImportError as error:
            raise RuntimeError(
                'bosdyn-client is not installed. Install '
                'requirements-field.txt on the Jetson before using the '
                'onboard depth cameras.'
            ) from error

        sdk = bosdyn.client.create_standard_sdk('SpotDepthCloud')
        robot = sdk.create_robot(self.spot_ip)
        self.authenticate(robot)
        try:
            robot.time_sync.wait_for_sync(timeout_sec=10.0)
        except Exception as error:
            # Time sync makes the image timestamps meaningful; without it
            # the clouds are still geometrically correct.
            self.get_logger().warning(
                f'Spot time sync did not establish ({error}); image '
                f'timestamps may be approximate.'
            )

        self.image_client = robot.ensure_client(
            ImageClient.default_service_name
        )
        self.discover_sources(image_pb2.ImageSource.IMAGE_TYPE_DEPTH)
        self.get_logger().info(
            f'Connected to Spot at {self.spot_ip}; depth sources: '
            + ', '.join(self.source_cameras)
        )

    def authenticate(self, robot):
        """Log in as the payload if we have payload credentials, else as a user."""
        guid = self.payload_guid or os.environ.get('BOSDYN_PAYLOAD_GUID')
        secret = self.payload_secret or os.environ.get('BOSDYN_PAYLOAD_SECRET')
        if guid and secret:
            robot.authenticate_from_payload_credentials(guid, secret)
            return

        username = self.spot_username or os.environ.get(
            'BOSDYN_CLIENT_USERNAME'
        )
        password = self.spot_password or os.environ.get(
            'BOSDYN_CLIENT_PASSWORD'
        )
        if not username or not password:
            raise RuntimeError(
                'Spot credentials are not configured. Set SPOT_USERNAME and '
                'SPOT_PASSWORD in config/credentials.env, or register the Jetson '
                'as a payload and set SPOT_PAYLOAD_GUID/SPOT_PAYLOAD_SECRET.'
            )
        robot.authenticate(username, password)

    def discover_sources(self, depth_image_type):
        """Ask the robot what depth cameras it has rather than assuming.

        A hardcoded list misses an arm camera and, worse, fails the whole
        request rather than just its own image when a name is wrong.
        """
        sources = list(self.image_client.list_image_sources())
        chosen = select_depth_sources(
            sources, depth_image_type, self.camera_filter or None
        )
        self.depth_scales = build_depth_scales(sources)
        self.source_cameras = {
            source.name: camera_name_from_source(source.name)
            for source in chosen
        }
        self.cameras = sorted(set(self.source_cameras.values()))
        self.requests = build_depth_requests(list(self.source_cameras))

        unscaled = [
            camera for camera in self.cameras
            if camera not in self.depth_scales
        ]
        if unscaled:
            self.get_logger().warning(
                'No depth scale advertised for ' + ', '.join(unscaled)
                + '; falling back to the documented 999 counts/m.'
            )

    # ---- per-tick work --------------------------------------------------

    def tick(self):
        if self.image_client is None:
            now = time.monotonic()
            if now - self.last_connect_attempt < self.reconnect_interval:
                return
            self.last_connect_attempt = now
            try:
                self.connect()
            except Exception as error:
                self.get_logger().warning(
                    f'Cannot connect to Spot: {error}',
                    throttle_duration_sec=10.0,
                )
                return

        map_tform_spot = self.lookup_map_tform_spot()
        if map_tform_spot is None:
            return

        try:
            # One RPC for every camera: separate calls would capture at
            # different instants and the clouds would not fuse while walking.
            responses = self.image_client.get_image(self.requests)
        except Exception as error:
            self.get_logger().warning(
                f'Spot image request failed; reconnecting: {error}',
                throttle_duration_sec=10.0,
            )
            self.image_client = None
            return

        collected = self.collect_points(responses, map_tform_spot)
        if collected is None:
            self.get_logger().warning(
                'No usable depth returns from Spot this tick',
                throttle_duration_sec=10.0,
            )
            return
        self.publish_cloud(*collected)

    def lookup_map_tform_spot(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                self.spot_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.25),
            )
        except TransformException as error:
            self.get_logger().warning(
                f'Waiting for {self.target_frame}->{self.spot_frame}: {error}',
                throttle_duration_sec=10.0,
            )
            return None
        return pose_matrix(
            transform.transform.rotation, transform.transform.translation
        )

    def collect_points(self, responses, map_tform_spot):
        """Deproject every response and stack them in the mission frame.

        Two products come out of the same images: the returns that become
        obstacles, and the rays that saw nothing and become free space.
        """
        clouds = []
        indices = []
        free_ends = []
        for response in responses:
            camera = self.source_cameras.get(
                response.source.name, camera_name_from_source(
                    response.source.name
                )
            )
            snapshot = response.shot.transforms_snapshot
            spot_tform_sensor = snapshot_transform(
                snapshot, self.spot_frame, response.shot.frame_name_image_sensor
            )
            if spot_tform_sensor is None:
                self.get_logger().error(
                    f'Cannot express {response.source.name} in '
                    f'"{self.spot_frame}". Frames in this snapshot: '
                    + ', '.join(snapshot_frames(snapshot)),
                    throttle_duration_sec=10.0,
                )
                continue

            try:
                sensor_points = depth_response_to_points(
                    response,
                    self.min_range,
                    self.max_range,
                    self.decimate,
                    self.depth_scales.get(camera, FALLBACK_DEPTH_SCALE),
                )
            except DepthCaptureError as error:
                self.get_logger().warning(
                    f'{error}', throttle_duration_sec=10.0
                )
                continue
            ground_z = self.ground_height(snapshot)
            sensor_origin = spot_tform_sensor[:3, 3]

            # A camera that returned nothing has not failed - in the open
            # that is the normal case, and its free rays are the whole
            # point. Do not skip the rest of this response.
            points = self.gate_height(
                transform_points(sensor_points, spot_tform_sensor),
                ground_z,
                sensor_origin,
            )
            if points.size:
                clouds.append(transform_points(points, map_tform_spot))
                indices.append(
                    np.full(len(points), camera_index(camera, self.cameras),
                            dtype=np.float32)
                )

            if not self.publish_free_rays:
                continue
            try:
                sensor_rays = depth_response_to_free_rays(
                    response,
                    self.max_range,
                    self.free_ray_decimate,
                    self.depth_scales.get(camera, FALLBACK_DEPTH_SCALE),
                )
            except DepthCaptureError:
                # Already reported for the obstacle pass on this response.
                continue
            if sensor_rays.size == 0:
                continue
            ends = clip_rays_to_band(
                sensor_origin,
                transform_points(sensor_rays, spot_tform_sensor),
                ground_z + self.min_height,
                ground_z + self.max_height,
            )
            # A ray clipped back to almost nothing clears no ground and
            # still costs a raytrace downstream.
            reach = np.linalg.norm(ends - sensor_origin, axis=1)
            ends = ends[reach >= self.min_range]
            if ends.size == 0:
                continue
            free_ends.append(transform_points(ends, map_tform_spot))

        points, source_index = self.thin(
            clouds, indices, self.max_points
        )
        free_points, _ = self.thin(free_ends, [], self.max_free_rays)
        if points is None and free_points is None:
            return None
        return points, source_index, free_points

    @staticmethod
    def thin(clouds, indices, budget):
        """Stack per-camera arrays and stride them down to a budget.

        Uniform stride keeps the spatial spread of every camera; taking the
        first N would map only whichever camera answered first.
        """
        if not clouds:
            return None, None
        points = np.vstack(clouds)
        tags = np.concatenate(indices) if indices else None
        if len(points) > budget:
            stride = int(np.ceil(len(points) / budget))
            points = points[::stride]
            if tags is not None:
                tags = tags[::stride]
        return points, tags

    def ground_height(self, snapshot):
        """Where the ground plane sits, along ``spot_frame``'s gravity axis.

        Taken from the body rather than from the frame origin so it follows
        the robot up and down a slope or a stair, and read from the shot's
        own snapshot so it belongs to the same instant as the pixels.
        """
        spot_tform_body = snapshot_transform(
            snapshot, self.spot_frame, BODY_FRAME
        )
        body_z = 0.0 if spot_tform_body is None else float(
            spot_tform_body[2, 3]
        )
        return body_z - self.standing_height

    def gate_height(self, points, ground_z, sensor_origin):
        """Apply the configured obstacle band to one camera's returns."""
        return gate_obstacle_height(
            points,
            sensor_origin,
            ground_z,
            self.min_height,
            self.max_height,
            self.ground_slope_tolerance,
        )

    def publish_cloud(self, points, source_index, free_points):
        """Publish obstacles and no-return ray ends as one cloud.

        They travel together because they come from the same shot and the
        integrator has to trace them from the same origin. The ``ray`` field
        is what tells them apart: 0 is something the cameras saw, 1 is a ray
        that reached the end of its range without seeing anything, and the
        integrator clears along it without marking its far end occupied.
        A consumer that reads only x/y/z gets the obstacles plus a scatter
        of harmless points at the sensing horizon, so the field is optional
        rather than load-bearing.
        """
        columns = []
        names = ['x', 'y', 'z']
        if points is None:
            points = np.zeros((0, 3), dtype=np.float32)
            source_index = np.zeros(0, dtype=np.float32)
        if free_points is None:
            free_points = np.zeros((0, 3), dtype=np.float32)
        columns.append(
            np.vstack([points, free_points]).astype(np.float32)
        )
        if self.publish_source_index:
            names.append('intensity')
            columns.append(np.concatenate([
                source_index,
                # Free rays belong to no single camera worth colouring by.
                np.full(len(free_points), -1.0, dtype=np.float32),
            ])[:, None])
        if self.publish_free_rays:
            names.append('ray')
            columns.append(np.concatenate([
                np.zeros(len(points), dtype=np.float32),
                np.ones(len(free_points), dtype=np.float32),
            ])[:, None])

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.target_frame
        payload = np.hstack(columns).astype(np.float32)
        if len(names) == 3:
            cloud = point_cloud2.create_cloud_xyz32(header, payload)
        else:
            fields = [
                PointField(name=name, offset=4 * index,
                           datatype=PointField.FLOAT32, count=1)
                for index, name in enumerate(names)
            ]
            cloud = point_cloud2.create_cloud(header, fields, payload)
        self.publisher.publish(cloud)
        self.get_logger().info(
            f'Published {len(points)} obstacle points and '
            f'{len(free_points)} free rays in {self.target_frame} from '
            f'{len(self.source_cameras)} cameras',
            throttle_duration_sec=5.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = SpotDepthCloud()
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
