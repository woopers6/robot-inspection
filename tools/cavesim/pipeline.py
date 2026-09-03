"""One sensing tick, driven entirely through the shipping field code.

The simulator's whole job is to produce depth arrays plus intrinsics and a
pose. From there every step -- deprojection, free rays, the ground-relative
height gate, the band clip, the ray tracing into the occupancy grid -- is
the code the robot runs, imported rather than reimplemented.
"""
import numpy as np

from . import raycast, realcode


def camera_matrix(camera):
    matrix = np.eye(4, dtype=np.float32)
    matrix[:3, :3] = camera.rotation
    matrix[:3, 3] = camera.translation
    return matrix


def observe(cave, rig, pose, params, dropout, rng, integrator):
    """Render the rig at ``pose`` and fold the result into the real map.

    ``pose`` is (x, y, yaw) in world metres and radians. Returns the count
    of obstacle points and free rays contributed, for reporting.
    """
    body_x, body_y, body_yaw = pose
    ground_z = float(cave.floor_at(body_x, body_y))
    obstacles = []
    free_rays = []

    for camera in rig.cameras(body_x, body_y, body_yaw, ground_z):
        depth = raycast.depth_image(cave, camera, params.max_range)
        depth = dropout.apply(depth, params.max_range, rng)
        matrix = camera_matrix(camera)
        origin = camera.translation

        points = realcode.deproject(
            depth, camera.fx, camera.fy, camera.cx, camera.cy,
            params.min_range, params.max_range, decimate=1,
        )
        if len(points):
            world = realcode.transform_points(points, matrix)
            kept = realcode.gate_obstacle_height(
                world, origin, ground_z, params.min_height,
                params.max_height, params.slope_tolerance,
            )
            if len(kept):
                obstacles.append(kept)

        ends = realcode.free_ray_endpoints(
            depth, camera.fx, camera.fy, camera.cx, camera.cy,
            params.max_range,
            decimate=max(1, params.free_ray_decimate // params.decimate),
        )
        if len(ends):
            world_ends = realcode.transform_points(ends, matrix)
            clipped = realcode.clip_rays_to_band(
                origin, world_ends, params.depth_min_z, params.depth_max_z)
            if len(clipped):
                free_rays.append(clipped)

    obstacle_points = (
        np.vstack(obstacles) if obstacles else np.zeros((0, 3), dtype=np.float32))
    free_points = (
        np.vstack(free_rays) if free_rays else np.zeros((0, 3), dtype=np.float32))
    if len(obstacle_points) or len(free_points):
        integrator.integrate(obstacle_points, free_points, body_x, body_y)
    return len(obstacle_points), len(free_points)
