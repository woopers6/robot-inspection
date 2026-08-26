"""Turn Spot's onboard depth cameras into point clouds.

This module is the depth-source layer for the onboard-depth pipeline: it
knows how to find Spot's depth cameras, pull them, and deproject them into
metric points. It knows nothing about ROS, and every piece of geometry in it
takes plain numbers, so the maths can be exercised without a robot on the
other end of the wire. ``spot_depth_cloud`` wraps it into a ROS node.

Reading images needs authentication and nothing else - no lease, no E-Stop,
no motor power. The robot can be sitting, standing or walking.

Things that are true of Spot's depth cameras and are easy to get wrong:

  * ``depth_scale`` is 999, not 1000, and it is left unset on the
    ``*_depth_in_visual_frame`` sources. Assuming 1000 reads every range
    about 0.1% long, silently. ``build_depth_scales`` inherits the value
    from whichever sibling source declares one.
  * The intrinsics are in the optical convention: +x right, +y down, +z
    forward along the lens axis. Getting the sign of y wrong flips the map
    vertically, which is hard to spot because the ground still looks flat.
  * Requests must ask for ``FORMAT_RAW`` + ``PIXEL_FORMAT_DEPTH_U16``
    explicitly. Left to itself the service may answer with RLE or JPEG, and
    ``np.frombuffer`` then produces garbage rather than an error.
  * Useful range is 0.3-4 m. These are projector-assisted stereo pairs, not
    lidar. Past about 4 m the returns are noise.
  * Every shot carries its own ``transforms_snapshot``. Use it. A cached
    extrinsic is wrong the moment the body moves, and the front cameras'
    images are rotated ~90 degrees in image space, so the transform is doing
    real work rather than being a formality.
"""
import numpy as np


DEPTH_SUFFIX = '_depth'
VISUAL_DEPTH_SUFFIX = '_depth_in_visual_frame'

# Spot reports 999 on its native depth sources. Used only when a source
# declares no scale of its own and has no sibling to inherit from.
FALLBACK_DEPTH_SCALE = 999.0

_SOURCE_SUFFIXES = (
    VISUAL_DEPTH_SUFFIX,
    DEPTH_SUFFIX,
    '_fisheye_image',
    '_color_image',
    '_image',
)

# Stable ordering for the per-point source index, so "colour by source" means
# the same thing from one run to the next. Anything unlisted (hand_depth on a
# robot with an arm, a payload camera) is numbered after these, alphabetically.
CAMERA_ORDER = ('frontleft', 'frontright', 'left', 'right', 'back')


class DepthCaptureError(RuntimeError):
    """A capture problem worth reporting to the operator verbatim."""


def camera_name_from_source(source_name):
    """``'frontleft_depth_in_visual_frame'`` -> ``'frontleft'``."""
    for suffix in _SOURCE_SUFFIXES:
        if source_name.endswith(suffix):
            return source_name[:-len(suffix)]
    return source_name


def camera_index(camera, cameras):
    """Position of ``camera`` in a stable ordering of ``cameras``."""
    if camera in CAMERA_ORDER:
        return CAMERA_ORDER.index(camera)
    extra = sorted(name for name in cameras if name not in CAMERA_ORDER)
    if camera in extra:
        return len(CAMERA_ORDER) + extra.index(camera)
    return len(CAMERA_ORDER) + len(extra)


def select_depth_sources(sources, depth_image_type, cameras=None):
    """Pick the native depth sources to stream from.

    Discovery rather than a hardcoded list, so a robot with an arm or an
    extra payload camera is picked up without a config change. The
    ``*_depth_in_visual_frame`` variants are skipped: they are the same data
    reprojected into the fisheye camera, at the cost of a missing depth
    scale and a smaller valid region.

    ``depth_image_type`` is passed in rather than imported so this stays
    usable - and testable - without the Spot SDK installed.
    """
    depth = [
        source for source in sources if source.image_type == depth_image_type
    ]
    if not depth:
        raise DepthCaptureError(
            'This robot advertises no depth image sources.'
        )

    native = [
        source for source in depth
        if source.name.endswith(DEPTH_SUFFIX)
        and not source.name.endswith(VISUAL_DEPTH_SUFFIX)
    ]
    chosen = native or depth

    if cameras:
        wanted = {name.strip().lower() for name in cameras if name.strip()}
        # Accept either a camera name ('back') or a full source name
        # ('back_depth'), because both spellings turn up in config files.
        filtered = [
            source for source in chosen
            if camera_name_from_source(source.name).lower() in wanted
            or source.name.lower() in wanted
        ]
        if not filtered:
            available = sorted(
                camera_name_from_source(source.name) for source in chosen
            )
            raise DepthCaptureError(
                'None of the requested cameras {} exist on this robot. '
                'Available: {}'.format(sorted(wanted), available)
            )
        chosen = filtered

    return sorted(chosen, key=lambda source: source.name)


def build_depth_scales(sources):
    """Map camera name -> depth scale, from whichever source declares one.

    Spot reports ``depth_scale = 999`` on the native ``*_depth`` sources but
    leaves it unset on ``*_depth_in_visual_frame``. Borrowing the sibling's
    value beats assuming 1000.
    """
    scales = {}
    for source in sources:
        if getattr(source, 'depth_scale', 0):
            scales.setdefault(
                camera_name_from_source(source.name), float(source.depth_scale)
            )
    return scales


def deproject(depth_m, fx, fy, cx, cy, min_range, max_range, decimate=1):
    """Deproject a metric depth image into Nx3 points in the sensor frame.

    Returns points in the optical convention the intrinsics are expressed
    in: +x right, +y down, +z forward along the lens axis.

    Decimation is applied to the image, not to the finished cloud, so the
    cost of the deprojection falls with it. The principal point and focal
    lengths scale with the stride, which keeps the geometry exact rather
    than approximately right.
    """
    depth_m = np.asarray(depth_m, dtype=np.float32)
    decimate = max(1, int(decimate))
    if decimate > 1:
        depth_m = depth_m[::decimate, ::decimate]
        fx, fy = fx / decimate, fy / decimate
        cx, cy = cx / decimate, cy / decimate

    valid = (depth_m > 0.0) & (depth_m >= min_range) & (depth_m <= max_range)
    rows, cols = np.nonzero(valid)
    if rows.size == 0:
        return np.zeros((0, 3), dtype=np.float32)

    z = depth_m[rows, cols]
    x = (cols.astype(np.float32) - cx) * z / fx
    y = (rows.astype(np.float32) - cy) * z / fy
    return np.stack([x, y, z], axis=-1).astype(np.float32)


def free_ray_endpoints(depth_m, fx, fy, cx, cy, max_range, decimate=1):
    """Endpoints of the rays that saw *nothing*, in the sensor frame.

    Open ground is the case that breaks a naive depth map. A pixel aimed at
    an empty field returns zero, ``deproject`` drops it, and the occupancy
    integrator - which only ever writes free space along a ray that ends in
    a point - is left with nothing to trace. The map stays unknown, so there
    are no frontier cells to explore towards and no open cells to scan from.

    Knowing a ray saw nothing out to ``max_range`` is real information: that
    column is empty. This returns one endpoint per such pixel, at exactly
    ``max_range`` along the pixel's own direction, so the caller can trace
    them as free space and mark nothing occupied at the far end.

    ``decimate`` is deliberately coarser than the obstacle stride: free rays
    are the majority of the image in the open and each one costs a raytrace
    downstream, while a thinned fan of them clears the same ground.
    """
    depth_m = np.asarray(depth_m, dtype=np.float32)
    decimate = max(1, int(decimate))
    if decimate > 1:
        depth_m = depth_m[::decimate, ::decimate]
        fx, fy = fx / decimate, fy / decimate
        cx, cy = cx / decimate, cy / decimate

    # A return beyond the trusted range is as good as no return: we know the
    # column is clear up to max_range and nothing about what lies past it.
    empty = (depth_m <= 0.0) | (depth_m > max_range)
    rows, cols = np.nonzero(empty)
    if rows.size == 0:
        return np.zeros((0, 3), dtype=np.float32)

    x = (cols.astype(np.float32) - cx) / fx
    y = (rows.astype(np.float32) - cy) / fy
    direction = np.stack([x, y, np.ones_like(x)], axis=-1)
    direction /= np.linalg.norm(direction, axis=1, keepdims=True)
    return (direction * float(max_range)).astype(np.float32)


def gate_obstacle_height(points, sensor_origin, ground_z, min_height,
                         max_height, slope_tolerance=0.0):
    """Keep only the returns that belong in a 2D obstacle map.

    Heights are measured from the GROUND, not from the body, so
    ``min_height`` means what it says: anything standing at least that tall
    is an obstacle. That is what lets a site whose only features lie on the
    ground map at all - a floor set near body height quietly deletes every
    kerb, pallet and cable coil, which on an open site is everything there
    is.

    The floor of the band rises with range by ``slope_tolerance`` per metre.
    Real ground is not a plane and stereo range error grows with distance,
    so a fixed floor either hides near-field clutter or paints far ground as
    a wall; a floor that opens out with range does neither.
    """
    points = np.asarray(points, dtype=np.float32)
    if points.size == 0:
        return points.reshape((0, 3))
    sensor_origin = np.asarray(sensor_origin, dtype=np.float32).reshape(3)

    height = points[:, 2] - ground_z
    reach = np.linalg.norm(points[:, :2] - sensor_origin[:2], axis=1)
    floor = min_height + slope_tolerance * reach
    return points[(height >= floor) & (height <= max_height)]


def clip_rays_to_band(origin, endpoints, min_z, max_z):
    """Shorten each ray where it leaves the height band being mapped.

    A ray that saw nothing only proves the column is empty *while it is
    inside the slice the map represents*. A ray angled up leaves over the
    top and says nothing about the obstacle it flew above; one angled down
    at open ground leaves through the bottom exactly where the ground is.
    Clipping at the crossing keeps every metre of clearing that is true and
    discards the rest, which is what makes downward-tilted cameras useful
    over open terrain instead of dangerous.

    ``origin`` and ``endpoints`` are in the same gravity-aligned frame, and
    the origin is assumed to be inside the band (it is the camera, on the
    body). Returns the clipped endpoints.
    """
    endpoints = np.asarray(endpoints, dtype=np.float32)
    if endpoints.size == 0:
        return endpoints.reshape((0, 3))
    origin = np.asarray(origin, dtype=np.float32).reshape(3)

    delta_z = endpoints[:, 2] - origin[2]
    # Fraction of the ray that can be trusted: 1.0 unless it crosses a
    # boundary, in which case the crossing point.
    fraction = np.ones(len(endpoints), dtype=np.float32)
    rising = delta_z > 1e-6
    falling = delta_z < -1e-6
    with np.errstate(divide='ignore', invalid='ignore'):
        fraction[rising] = np.minimum(
            fraction[rising], (max_z - origin[2]) / delta_z[rising]
        )
        fraction[falling] = np.minimum(
            fraction[falling], (min_z - origin[2]) / delta_z[falling]
        )
    fraction = np.clip(fraction, 0.0, 1.0)
    return (origin + (endpoints - origin) * fraction[:, None]).astype(
        np.float32
    )


def transform_points(points, matrix):
    """Apply a 4x4 rigid transform to an Nx3 array of points."""
    points = np.asarray(points, dtype=np.float32)
    if points.size == 0:
        return points.reshape((0, 3))
    matrix = np.asarray(matrix, dtype=np.float32)
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def decode_depth_meters(response, fallback_scale=FALLBACK_DEPTH_SCALE):
    """Decode a depth ``ImageResponse`` into a float32 array of metres."""
    from bosdyn.api import image_pb2

    image = response.shot.image
    if image.format != image_pb2.Image.FORMAT_RAW:
        raise DepthCaptureError(
            'Depth source {} answered with format {} instead of RAW; the '
            'bytes are compressed and cannot be read as depth.'.format(
                response.source.name, image.format
            )
        )
    if image.pixel_format != image_pb2.Image.PIXEL_FORMAT_DEPTH_U16:
        raise DepthCaptureError(
            'Depth source {} answered with pixel format {} instead of '
            'DEPTH_U16.'.format(response.source.name, image.pixel_format)
        )
    raw = np.frombuffer(image.data, dtype='<u2').reshape(
        image.rows, image.cols
    )
    scale = response.source.depth_scale or fallback_scale
    return raw.astype(np.float32) / float(scale)


def depth_response_to_points(response, min_range, max_range, decimate=1,
                             fallback_scale=FALLBACK_DEPTH_SCALE):
    """Deproject one depth response into Nx3 points in its sensor frame."""
    source = response.source
    if not source.HasField('pinhole'):
        raise DepthCaptureError(
            'Depth source {} carries no pinhole model, so its pixels cannot '
            'be turned into metric points.'.format(source.name)
        )
    intrinsics = source.pinhole.intrinsics
    return deproject(
        decode_depth_meters(response, fallback_scale),
        intrinsics.focal_length.x,
        intrinsics.focal_length.y,
        intrinsics.principal_point.x,
        intrinsics.principal_point.y,
        min_range,
        max_range,
        decimate,
    )


def depth_response_to_free_rays(response, max_range, decimate=1,
                                fallback_scale=FALLBACK_DEPTH_SCALE):
    """Endpoints of one response's no-return rays, in its sensor frame."""
    source = response.source
    if not source.HasField('pinhole'):
        raise DepthCaptureError(
            'Depth source {} carries no pinhole model, so its pixels cannot '
            'be turned into metric points.'.format(source.name)
        )
    intrinsics = source.pinhole.intrinsics
    return free_ray_endpoints(
        decode_depth_meters(response, fallback_scale),
        intrinsics.focal_length.x,
        intrinsics.focal_length.y,
        intrinsics.principal_point.x,
        intrinsics.principal_point.y,
        max_range,
        decimate,
    )


def build_depth_requests(source_names):
    """One image request per source, pinned to raw 16-bit depth.

    Every source goes into a single ``get_image`` call: separate calls would
    capture at different instants, and the clouds would not fuse cleanly
    while the robot is walking.
    """
    from bosdyn.api import image_pb2
    from bosdyn.client.image import build_image_request

    return [
        build_image_request(
            name,
            pixel_format=image_pb2.Image.PIXEL_FORMAT_DEPTH_U16,
            image_format=image_pb2.Image.FORMAT_RAW,
            quality_percent=100,
        )
        for name in source_names
    ]


def snapshot_transform(snapshot, frame_a, frame_b):
    """4x4 ``frame_a <- frame_b`` from a shot's own transform snapshot.

    ``None`` when the snapshot does not relate the two frames, which is how
    a caller finds out that e.g. ``vision`` is not available on this robot.
    """
    from bosdyn.client.frame_helpers import get_a_tform_b

    pose = get_a_tform_b(snapshot, frame_a, frame_b)
    if pose is None:
        return None
    return np.asarray(pose.to_matrix(), dtype=np.float64)


def snapshot_frames(snapshot):
    """Frame names present in a transform snapshot, for error messages.

    Only ever called on a path where something has already gone wrong, so it
    must not add a second failure of its own.
    """
    try:
        return sorted(snapshot.child_to_parent_edge_map.keys())
    except AttributeError:
        return []
