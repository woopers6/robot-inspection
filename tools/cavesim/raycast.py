"""Ray marching against a 2.5D cave, vectorised in numpy.

No mesh, no BVH, no dependency. Because the world is a height field plus a
solid mask, "is this point inside rock?" is three array lookups, so marching
every ray in lockstep and retiring them as they hit is fast enough to run an
exploration episode in seconds on a CPU.

The output is a **z-depth** image, not a ray length, because that is what
``spot_depth_capture.deproject`` consumes: it treats the pixel value as the
z component of the point and scales x and y by the intrinsics. Returning
ray length here would tilt every point cloud outwards by a few per cent at
the image edges -- exactly the kind of quiet frame error the real pipeline
is careful about.
"""
import numpy as np


def pixel_directions(width, height, fx, fy, cx, cy):
    """Unit ray directions in the optical frame: +x right, +y down, +z fwd."""
    cols, rows = np.meshgrid(
        np.arange(width, dtype=np.float32),
        np.arange(height, dtype=np.float32),
    )
    x = (cols - cx) / fx
    y = (rows - cy) / fy
    directions = np.stack([x, y, np.ones_like(x)], axis=-1).reshape(-1, 3)
    norms = np.linalg.norm(directions, axis=1, keepdims=True)
    return (directions / norms).astype(np.float32), norms[:, 0].astype(np.float32)


def march(cave, origin, directions_world, max_range, step=0.03):
    """First solid hit along each ray. Returns ray length, 0.0 for no hit.

    Rays retire as they hit, so the cost tracks how much of the image is
    close-range rock rather than the full image depth every step.
    """
    count = directions_world.shape[0]
    hit_t = np.zeros(count, dtype=np.float32)
    live = np.ones(count, dtype=bool)
    origin = np.asarray(origin, dtype=np.float32)

    steps = int(np.ceil(max_range / step))
    for index in range(1, steps + 1):
        if not live.any():
            break
        t = index * step
        points = origin[None, :] + directions_world[live] * t
        solid = cave.solid(points[:, 0], points[:, 1], points[:, 2])
        if solid.any():
            indices = np.nonzero(live)[0][solid]
            hit_t[indices] = t
            live[indices] = False
    return hit_t


def depth_image(cave, camera, max_range, step=0.03):
    """Render one camera to a z-depth image in metres, 0.0 where nothing hit."""
    directions, norms = pixel_directions(
        camera.width, camera.height, camera.fx, camera.fy, camera.cx, camera.cy)
    directions_world = directions @ camera.rotation.T
    hit_t = march(cave, camera.translation, directions_world, max_range, step)
    # Ray length -> z-depth: the z component of a unit ray is 1/|raw ray|.
    z_depth = hit_t / norms
    return z_depth.reshape(camera.height, camera.width)
