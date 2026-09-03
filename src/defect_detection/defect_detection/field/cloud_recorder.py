"""Record what the cameras saw, sparsely, so a mission can be replayed.

Nothing else in the stack keeps the depth data. The occupancy map is a 2D
flattening of it and the mission summary is a few poses, so once a run is
over there is no way to look at what the robot actually saw - to check a
map against the site it came from, to work out why a frontier looked
promising, or to show anyone what happened.

This node subscribes to the same cloud the map consumes and writes it to
disk as it arrives. Two things keep it cheap enough to leave running
during a real mission:

  * every frame is voxel-downsampled before it is stored, which is where
    almost all the saving is - successive frames are mostly the same
    surfaces seen from a step further on;
  * it only writes. No transforms, no accumulation in memory, no second
    pass. The expensive merge happens later, off the robot, in
    ``tools/replay``.

The output is a plain directory of numpy-readable files plus a PLY, so
CloudCompare, MeshLab, Blender or Open3D open it with nothing installed
from this project. See ``cloud_session`` for the format.
"""
from pathlib import Path
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from defect_detection.field.cloud_session import (
    SessionWriter,
    height_colors,
    voxel_downsample,
    write_ply,
)


def yaw_from_quaternion(rotation):
    siny_cosp = 2.0 * (rotation.w * rotation.z + rotation.x * rotation.y)
    cosy_cosp = 1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z)
    return float(np.arctan2(siny_cosp, cosy_cosp))


class CloudRecorder(Node):
    """Write the depth cloud to a session directory as the mission runs."""

    def __init__(self):
        super().__init__('cloud_recorder')

        self.declare_parameter('points_topic', '/depth/points')
        self.declare_parameter('status_topic', '/recording/status')
        self.declare_parameter('output_root', '~/inspection_sessions')
        self.declare_parameter('session_name', '')
        self.declare_parameter('target_frame', 'vision')
        self.declare_parameter('base_frame', 'body')
        # Per-frame sparsity. 5 cm is well inside the map's own 10 cm cell,
        # so a replay never looks coarser than the map built from it.
        self.declare_parameter('voxel_size_m', 0.05)
        # A hard ceiling per frame, after downsampling, so a pathological
        # scene cannot fill the Jetson's disk mid-mission.
        self.declare_parameter('max_points_per_frame', 6000)
        # Record at a fraction of the cloud rate. The publisher runs at 2 Hz
        # and the robot walks at about 0.5 m/s, so every frame is roughly a
        # 25 cm step - keeping every other one still yields a dense replay.
        self.declare_parameter('record_every_n', 1)
        # Free rays are most of the points in the open and they are not
        # surfaces, so they bloat a session without making a better picture.
        # Kept off by default, available because they are what makes open
        # ground mappable and are worth seeing when that is the question.
        self.declare_parameter('record_free_rays', False)
        # Written on shutdown, and periodically so a killed run still leaves
        # something openable.
        # A stationary robot sees the same surfaces every tick, so recording
        # every frame stores the same points over and over: a five-minute
        # stationary test wrote 1.05 million points of which 32 thousand were
        # unique. Skipping frames the robot has not moved for collapses that
        # without losing anything - the replay is of where it went, and it did
        # not go anywhere. At 0.5 m/s and 2 Hz a real run steps about 25 cm
        # between frames, so 0.15 m keeps essentially all of them.
        self.declare_parameter('min_frame_spacing_m', 0.15)
        # ...but not forever. A long pause at a scan station should still
        # leave a few frames, so one is kept every this many seconds however
        # still the robot is. 0 disables the time rule.
        self.declare_parameter('idle_frame_period_sec', 20.0)
        self.declare_parameter('accumulate_voxel_size_m', 0.05)
        self.declare_parameter('autosave_every_frames', 200)
        # A recording must never be able to take a mission down. At the
        # defaults a session runs about 2 MB per minute, so 2000 MB is
        # roughly sixteen hours - but a dense site or a raised point budget
        # can be many times that, and a full disk stops ROS logging, the
        # mission summary and the journal, not just this node. On reaching
        # the cap it stops recording and says so; the mission continues.
        self.declare_parameter('max_session_megabytes', 2000.0)

        self.points_topic = self.string_param('points_topic')
        self.target_frame = self.string_param('target_frame')
        self.base_frame = self.string_param('base_frame')
        self.voxel_size = self.double_param('voxel_size_m')
        self.max_points = self.int_param('max_points_per_frame')
        self.record_every = max(1, self.int_param('record_every_n'))
        self.record_free_rays = self.get_parameter(
            'record_free_rays'
        ).get_parameter_value().bool_value
        self.min_frame_spacing = self.double_param('min_frame_spacing_m')
        self.idle_frame_period = self.double_param('idle_frame_period_sec')
        self.last_recorded_pose = None
        self.last_recorded_time = 0.0
        self.skipped = 0
        self.accumulate_voxel = self.double_param('accumulate_voxel_size_m')
        self.autosave_every = self.int_param('autosave_every_frames')
        self.max_megabytes = self.double_param('max_session_megabytes')
        self.stopped = False

        name = self.string_param('session_name') or time.strftime(
            'session_%Y%m%d_%H%M%S'
        )
        root = Path(self.string_param('output_root')).expanduser()
        self.session_dir = root / name
        self.session_dir.mkdir(parents=True, exist_ok=True)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.status_publisher = self.create_publisher(
            String, self.string_param('status_topic'), 10
        )

        self.writer = SessionWriter(
            str(self.session_dir),
            meta={
                'points_topic': self.points_topic,
                'target_frame': self.target_frame,
                'voxel_size_m': self.voxel_size,
                'max_points_per_frame': self.max_points,
                'record_every_n': self.record_every,
                'record_free_rays': self.record_free_rays,
                'started': time.strftime('%Y-%m-%dT%H:%M:%S'),
            },
        )
        self.seen = 0
        self.stored = 0
        self.stored_points = 0

        self.create_subscription(
            PointCloud2,
            self.points_topic,
            self.cloud_callback,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f'Recording {self.points_topic} to {self.session_dir} '
            f'(voxel {self.voxel_size:.2f} m, '
            f'<={self.max_points} points/frame, every {self.record_every})'
        )

    def string_param(self, name):
        return self.get_parameter(name).get_parameter_value().string_value

    def double_param(self, name):
        return self.get_parameter(name).get_parameter_value().double_value

    def int_param(self, name):
        return self.get_parameter(name).get_parameter_value().integer_value

    def cloud_callback(self, cloud):
        if self.stopped:
            return
        self.seen += 1
        if (self.seen - 1) % self.record_every:
            return

        pose = self.robot_pose()
        if not self.worth_recording(pose):
            self.skipped += 1
            return

        points = self.read_cloud(cloud)
        if points is None or len(points) == 0:
            return
        if not self.record_free_rays:
            points = points[points[:, 4] < 0.5]
            if len(points) == 0:
                return

        points = voxel_downsample(points, self.voxel_size)
        if len(points) > self.max_points:
            # Uniform stride, not a head truncation: the same argument as
            # everywhere else in the stack, so one camera does not end up
            # standing in for the whole field of view.
            points = points[::int(np.ceil(len(points) / self.max_points))]

        stamp = cloud.header.stamp.sec + cloud.header.stamp.nanosec * 1e-9
        self.writer.add_frame(points, stamp=stamp, pose=pose)
        self.last_recorded_pose = pose
        self.last_recorded_time = time.monotonic()
        self.stored += 1
        self.stored_points += len(points)

        if self.autosave_every > 0 and self.stored % self.autosave_every == 0:
            self.write_accumulated()
        if 0.0 < self.max_megabytes <= self.megabytes():
            self.stop_recording()
            return
        self.publish_status(
            f'{self.stored} frames, {self.stored_points} points, '
            f'{self.megabytes():.1f} MB'
            + (f' ({self.skipped} skipped, robot stationary)'
               if self.skipped else '')
        )

    def worth_recording(self, pose):
        """Has the robot moved far enough, or waited long enough, to bother?

        Without a pose there is no way to tell, so record - losing frames is
        worse than storing a few extra.
        """
        if self.min_frame_spacing <= 0.0 or pose is None:
            return True
        if self.last_recorded_pose is None:
            return True
        moved = math.hypot(
            pose[0] - self.last_recorded_pose[0],
            pose[1] - self.last_recorded_pose[1],
        )
        if moved >= self.min_frame_spacing:
            return True
        idle = time.monotonic() - self.last_recorded_time
        return self.idle_frame_period > 0.0 and idle >= self.idle_frame_period

    def stop_recording(self):
        """Reached the size cap. Close cleanly and let the mission carry on."""
        self.stopped = True
        self.write_accumulated()
        self.writer.flush()
        self.publish_status(
            f'recording stopped at the {self.max_megabytes:.0f} MB cap after '
            f'{self.stored} frames. The mission continues; raise '
            'RECORD_EVERY_N or max_session_megabytes to record more.'
        )
        self.get_logger().warning(
            f'Session size cap reached ({self.megabytes():.0f} MB). Recording '
            'stopped so the disk cannot fill; the mission is unaffected.'
        )

    def read_cloud(self, cloud):
        """Points as (N, 5): x, y, z, camera, ray.

        A cloud without the extra fields still records - it is read as
        obstacles from an unnamed camera, which is the right reading of a
        sensor that cannot tell us otherwise.
        """
        try:
            data = point_cloud2.read_points_numpy(
                cloud,
                field_names=('x', 'y', 'z', 'intensity', 'ray'),
                skip_nans=True,
            )
            return np.asarray(data, dtype=np.float32).reshape(-1, 5)
        except Exception:
            pass
        try:
            data = point_cloud2.read_points_numpy(
                cloud, field_names=('x', 'y', 'z'), skip_nans=True
            )
        except Exception as error:
            self.get_logger().warning(
                f'Cannot read {self.points_topic}: {error}',
                throttle_duration_sec=10.0,
            )
            return None
        points = np.asarray(data, dtype=np.float32).reshape(-1, 3)
        return np.hstack([points, np.full((len(points), 2), -1.0, np.float32)])

    def robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame, self.base_frame, rclpy.time.Time()
            )
        except TransformException:
            return None
        translation = transform.transform.translation
        return (
            translation.x,
            translation.y,
            yaw_from_quaternion(transform.transform.rotation),
        )

    def megabytes(self):
        try:
            return (self.session_dir / 'points.f32').stat().st_size / 1e6
        except OSError:
            return 0.0

    def write_accumulated(self):
        """Merge the session into one PLY anyone can open."""
        from defect_detection.field.cloud_session import SessionReader

        self.writer.flush()
        try:
            reader = SessionReader(str(self.session_dir))
            merged = reader.accumulate(
                voxel_size=self.accumulate_voxel, obstacles_only=True
            )
            if len(merged) == 0:
                return
            write_ply(
                str(self.session_dir / 'accumulated.ply'),
                merged[:, :3],
                height_colors(merged[:, :3]),
            )
            message = f'Wrote accumulated.ply with {len(merged)} points'
            if rclpy.ok():
                self.get_logger().info(message)
            else:
                print(message)
        except Exception as error:
            # Never take the mission down for a recording problem.
            print(f'Could not write accumulated.ply: {error}')

    def publish_status(self, message):
        status = String()
        status.data = message
        self.status_publisher.publish(status)
        self.get_logger().info(message, throttle_duration_sec=10.0)

    def destroy_node(self):
        try:
            self.write_accumulated()
            self.writer.close()
            # print, not get_logger: this runs during shutdown, when rosout's
            # publisher context is already invalid and logging there produces
            # "Failed to publish log message" instead of the message.
            print(f'Session closed: {self.stored} frames in {self.session_dir}')
        except Exception as error:
            print(f'Could not close the session: {error}')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CloudRecorder()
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
