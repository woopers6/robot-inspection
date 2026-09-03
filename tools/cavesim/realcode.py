"""The shipping field code, imported and re-exported for the harness.

Every name here is the one the robot runs. If the harness ever needs a
behaviour this module cannot provide, the answer is to widen the seam in
the field code, never to copy the logic into the simulator -- a second
implementation is the drift this whole testbed exists to prevent.
"""
import sys
from pathlib import Path

from . import rosshim

rosshim.install()

PACKAGE_ROOT = Path(__file__).resolve().parents[2] / 'src' / 'defect_detection'
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from defect_detection.field.spot_depth_capture import (  # noqa: E402
    clip_rays_to_band,
    deproject,
    free_ray_endpoints,
    gate_obstacle_height,
    transform_points,
)
from defect_detection.field.grid_utils import (  # noqa: E402
    lookup_travel_distances,
    travel_distance_field,
)
from defect_detection.field.pointcloud_to_occupancy import (  # noqa: E402
    FREE,
    OCCUPIED,
    UNKNOWN,
    PointCloudToOccupancy,
)
from defect_detection.field.infrastructure_planner import (  # noqa: E402
    cluster_cells,
    unknown_adjacent,
)

__all__ = [
    'clip_rays_to_band', 'deproject', 'free_ray_endpoints',
    'gate_obstacle_height', 'transform_points', 'lookup_travel_distances',
    'travel_distance_field', 'FREE', 'OCCUPIED', 'UNKNOWN', 'cluster_cells',
    'unknown_adjacent', 'new_integrator',
]


def new_integrator(resolution):
    """A real PointCloudToOccupancy with only its map state initialised.

    __init__ wants parameters, publishers, subscriptions and a TF listener,
    none of which the map algorithm touches. Bypassing it keeps the shim
    small and keeps integrate/trace_free/ensure_bounds exactly as shipped.
    """
    integrator = object.__new__(PointCloudToOccupancy)
    integrator.resolution = float(resolution)
    integrator.grid = None
    integrator.grid_min_x = 0.0
    integrator.grid_min_y = 0.0
    return integrator
