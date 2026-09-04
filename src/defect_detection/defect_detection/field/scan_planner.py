import math
import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from defect_detection.field.grid_utils import (
    coarsen,
    free_space_distances,
    nearest_free_cell,
)


UNKNOWN = -1
FREE = 0
OCCUPIED = 100


def quaternion_from_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def box_fraction(mask, radius_cells):
    """Fraction of True cells in a square window around every cell.

    Uses an integral image so the whole map is scored in one pass, which
    keeps vantage selection cheap even on a large grid. The window is a
    (2*radius+1) square; near the map edge it shrinks to what fits.
    """
    height, width = mask.shape
    integral = np.zeros((height + 1, width + 1), dtype=np.int64)
    integral[1:, 1:] = np.cumsum(np.cumsum(mask.astype(np.int64), axis=0), axis=1)

    rows = np.arange(height)
    cols = np.arange(width)
    y0 = np.clip(rows - radius_cells, 0, height)
    y1 = np.clip(rows + radius_cells + 1, 0, height)
    x0 = np.clip(cols - radius_cells, 0, width)
    x1 = np.clip(cols + radius_cells + 1, 0, width)

    top = integral[y0][:, x1] - integral[y0][:, x0]
    bottom = integral[y1][:, x1] - integral[y1][:, x0]
    counts = bottom - top
    areas = (y1 - y0)[:, None] * (x1 - x0)[None, :]
    areas = np.maximum(areas, 1)
    return counts / areas


def visible_landmarks(free, occupied, cell, resolution, max_range_m, ray_count):
    """Structure the scanner can see from ``cell``.

    Returns ``{map cell index: (bearing, rays that landed on it)}``.

    Casts ``ray_count`` rays out to ``max_range_m`` and keeps the first
    occupied cell each one lands on - the outline of whatever surrounds the
    station, which is exactly the geometry the registration software has to match
    between two clouds. Rays are stopped by anything that is not known-free,
    so an unmapped gap never counts as a clear line of sight: a landmark is
    only claimed when the sightline to it was actually observed.
    """
    height, width = free.shape
    cell_y, cell_x = cell
    max_cells = max(1, int(round(max_range_m / resolution)))
    angles = np.linspace(0.0, 2.0 * math.pi, ray_count, endpoint=False)
    steps = np.arange(1, max_cells + 1)

    sample_x = cell_x + 0.5 + np.cos(angles)[:, None] * steps[None, :]
    sample_y = cell_y + 0.5 + np.sin(angles)[:, None] * steps[None, :]
    ray_x = np.floor(sample_x).astype(np.int64)
    ray_y = np.floor(sample_y).astype(np.int64)
    inside = (
        (ray_x >= 0) & (ray_x < width) & (ray_y >= 0) & (ray_y < height)
    )
    clipped_x = np.clip(ray_x, 0, width - 1)
    clipped_y = np.clip(ray_y, 0, height - 1)
    blocked = (~free[clipped_y, clipped_x]) | (~inside)
    is_landmark = occupied[clipped_y, clipped_x] & inside

    first = np.argmax(blocked, axis=1)
    rays = np.arange(ray_count)
    stopped = blocked[rays, first]
    landmarks = {}
    for ray in rays[stopped & is_landmark[rays, first]]:
        step = first[ray]
        index = int(clipped_y[ray, step]) * width + int(clipped_x[ray, step])
        bearing, hits = landmarks.get(index, (float(angles[ray]), 0))
        landmarks[index] = (bearing, hits + 1)
    return landmarks


def shared_landmark_overlap(here, there, width, resolution, sector_count):
    """How well two stations' visible structure overlaps, for registration.

    Returns ``(extent_m, fraction, sectors, spread_m)``:

      fraction - the share of the structure each station sees that the other
                 one sees too, taking the worse of the two directions.
                 Counted in sightlines rather than cells so it does not move
                 with the map resolution: it is "how much of this scan's view
                 of the site is common ground with the last scan", which is
                 the number the usual 30%-overlap rule of thumb for
                 cloud-to-cloud registration is about.
      extent_m - how far the shared structure reaches along its dominant
                 direction, and
      spread_m - how wide it is across that direction, both from the
                 covariance of the shared cells. Together they describe the
                 footprint the registration has to work with. spread_m is
                 the one that catches an overlap that looks generous but is
                 degenerate: shared structure strung out along a single flat
                 wall leaves the fit free to slide along that wall, and
                 Perspective either misaligns the pair or refuses it.
                 Anything with real depth to it - a corner, a pillar, a
                 second wall - reads well above zero.
      sectors  - how many bearing sectors around ``here`` contain shared
                 structure, i.e. whether the common ground surrounds the
                 station or all sits in one direction.
    """
    common = here.keys() & there.keys()
    if not common:
        return 0.0, 0.0, 0, 0.0

    here_hits = sum(hits for _, hits in here.values())
    there_hits = sum(hits for _, hits in there.values())
    shared_here = sum(here[index][1] for index in common)
    shared_there = sum(there[index][1] for index in common)
    fraction = min(
        shared_here / here_hits if here_hits else 0.0,
        shared_there / there_hits if there_hits else 0.0,
    )
    sectors = {
        int(here[index][0] / (2.0 * math.pi) * sector_count) % sector_count
        for index in common
    }

    indices = np.fromiter(common, dtype=np.int64, count=len(common))
    points = np.stack((indices // width, indices % width), axis=1).astype(float)
    if points.shape[0] < 2:
        return 0.0, fraction, len(sectors), 0.0
    eigenvalues = np.linalg.eigvalsh(np.cov(points, rowvar=False))
    spread = 2.0 * math.sqrt(max(float(eigenvalues[0]), 0.0)) * resolution
    extent = 2.0 * math.sqrt(max(float(eigenvalues[-1]), 0.0)) * resolution
    return extent, fraction, len(sectors), spread


def describe_overlap(report):
    """One-line, operator-readable summary of a station's overlap report."""
    if 'shared_fraction' not in report:
        note = report.get('note', 'no registration estimate')
        if 'travel_m' in report:
            return f'{report["travel_m"]:.1f}m walk from the last station, {note}'
        return note
    summary = (
        f'{report["shared_fraction"]:.0%} of the view shared with the last '
        f'station, over structure {report["shared_extent_m"]:.1f}m x '
        f'{report["shared_spread_m"]:.1f}m across '
        f'{report["shared_sectors"]} bearing sector(s)'
    )
    if 'travel_m' in report:
        summary = f'{report["travel_m"]:.1f}m walk, {summary}'
    if 'note' in report:
        summary = f'{summary} ({report["note"]})'
    return summary


class ScanPlanner(Node):
    """Choose where to take the X7 scans once the map is built.

    This runs after exploration, when the occupancy map is as complete as
    it is going to get. It scores every free cell the robot could stand on
    by two cheap, map-only measures:

      openness  - how much free space surrounds the cell, so the tripod has
                  clearance and a broad line of sight;
      centrality- how close the cell is to the centre of the mapped
                  structure, so a single scan captures as much of it as
                  possible.

    Stations are then picked as a *chain* rather than as the top few cells
    on the map, because the X7 clouds have to register to each other
    afterwards. Each station must satisfy two constraints relative to the
    one before it:

      travel  - no more than ``max_leg_travel_m`` of walking from the
                previous station, measured through free space rather than
                straight-line, so a long detour around a wall counts as the
                long walk it is;
      overlap - enough structure visible from *both* stations for
                Perspective's cloud-to-cloud registration to lock on: a
                minimum fraction of the two views in common, and common
                structure with enough extent, width and spread of bearing
                to constrain the fit rather than leaving it free to slide
                along one flat wall.

    If no candidate clears the overlap gate at the configured spacing, the
    spacing floor is relaxed (closer stations see more of the same
    structure) before the chain is abandoned - a shorter hop that registers
    beats a well-placed station whose cloud cannot be merged.

    The node drives to each station in turn and parks in an explicit SCAN
    state, where it
    holds position and waits for a human to release it to the next station
    (an operator "Next scan location" press, delivered over ROS as
    ``scan_complete``). It does not advance on a filesystem export or a
    timer by default, so the operator controls the pace. Once every station
    is done it reports scanning complete so the mission can walk home. No
    object detection is involved: the stations come only from the shape of
    the depth map.
    """

    def __init__(self):
        super().__init__('scan_planner')

        self.declare_parameter('map_topic', '/mapping/occupancy')
        self.declare_parameter('goal_topic', '/infrastructure/inspection_goal')
        self.declare_parameter('status_topic', '/infrastructure/planner_status')
        self.declare_parameter('target_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('start_scanning_topic', '/mission/start_scanning')
        self.declare_parameter(
            'scanning_complete_topic',
            '/mission/scanning_complete',
        )
        self.declare_parameter(
            'waypoint_arrived_topic',
            '/mission/waypoint_arrived',
        )
        self.declare_parameter('scan_required_topic', '/mission/scan_required')
        self.declare_parameter('scan_reason_topic', '/mission/scan_reason')
        self.declare_parameter('scan_complete_topic', '/mission/scan_complete')
        # How many scan stations to pick, and how far apart they must be so
        # the scans cover different parts of the site.
        self.declare_parameter('max_scan_stations', 3)
        self.declare_parameter('min_scan_separation_m', 8.0)
        # How close together the spacing floor may be relaxed when nothing at
        # the preferred spacing shares enough structure to register. Stations
        # closer than this add little coverage for the time they cost, so the
        # chain stops instead of planting a near-duplicate scan.
        self.declare_parameter('min_scan_separation_floor_m', 3.0)
        # A vantage must be at least this open (free fraction within the
        # openness radius) to be considered, so the robot never parks the
        # tripod in a tight spot.
        self.declare_parameter('openness_radius_m', 3.0)
        self.declare_parameter('min_openness', 0.6)
        # Falloff of the centrality term, in metres from the structure
        # centroid. Larger keeps far-but-open vantages competitive.
        self.declare_parameter('centrality_scale_m', 10.0)
        # Hard cap on how far the robot walks from one scan station to the
        # next, measured through free space. Keeps each leg short enough
        # that camera-only odometry has not drifted much by the time the
        # tripod is set down, and keeps consecutive scans close enough to
        # stand a chance of sharing structure.
        self.declare_parameter('max_leg_travel_m', 20.0)
        # Cell size the travel search runs at. Coarser than the map on
        # purpose: 0.25 m is well inside the arrival tolerance and makes the
        # bounded Dijkstra cheap.
        self.declare_parameter('travel_grid_resolution_m', 0.25)
        # Shared-landmark gate for cloud-to-cloud registration in whatever
        # software the scans are registered in. Landmarks are found by
        # raycasting the occupancy map
        # from each station out to landmark_range_m. Two consecutive stations
        # must then have at least min_shared_view_fraction of their view of
        # the site in common (the usual field rule of thumb for a
        # cloud-to-cloud fit is around 30% overlap), and that common
        # structure must be substantial enough to constrain the fit: it
        # reaches at least min_shared_landmark_extent_m along its dominant
        # direction, is at least min_shared_landmark_spread_m wide across it,
        # and falls in at least min_shared_bearing_sectors directions.
        #
        # The spread gate is the strictest of the four and the first one to
        # relax if the chain keeps stopping early on a site whose 2D outline
        # is genuinely near-linear (a long corridor, a pipe rack) - the
        # scanner's clouds carry vertical structure the occupancy map has
        # flattened away, so the registration has more to work with there
        # than this does.
        self.declare_parameter('landmark_range_m', 20.0)
        self.declare_parameter('landmark_ray_count', 180)
        self.declare_parameter('min_shared_view_fraction', 0.30)
        self.declare_parameter('min_shared_landmark_extent_m', 4.0)
        self.declare_parameter('min_shared_landmark_spread_m', 1.0)
        self.declare_parameter('min_shared_bearing_sectors', 3)
        self.declare_parameter('landmark_sector_count', 12)
        # True when a reference scan is taken at the mission start pose (the
        # console bridge's default). The first station then has to share
        # landmarks with that start pose too, not merely be within reach of
        # it, so the whole run chains back to the anchor scan.
        self.declare_parameter('reference_scan_at_start', True)
        # Candidate shortlist: vantages are thinned to one per
        # candidate_spacing_m and capped at max_station_candidates before the
        # per-candidate raycasting, which is the expensive part.
        self.declare_parameter('candidate_spacing_m', 1.0)
        self.declare_parameter('max_station_candidates', 60)
        # A drive that stalls still times out and skips the station. The
        # SCAN wait, though, is human-gated: scan_timeout_sec of 0 means the
        # robot parks and waits for the operator indefinitely, releasing
        # only on scan_complete. Set it above zero to add a safety net that
        # auto-skips a station the operator never releases.
        self.declare_parameter('leg_timeout_sec', 90.0)
        self.declare_parameter('scan_timeout_sec', 0.0)
        self.declare_parameter('scan_settle_sec', 2.0)
        # How often, in seconds, to re-announce that the robot is parked and
        # waiting for the operator so the console keeps showing the prompt.
        self.declare_parameter('scan_prompt_period_sec', 15.0)

        self.map_topic = self.get_parameter(
            'map_topic'
        ).get_parameter_value().string_value
        goal_topic = self.get_parameter(
            'goal_topic'
        ).get_parameter_value().string_value
        status_topic = self.get_parameter(
            'status_topic'
        ).get_parameter_value().string_value
        self.target_frame = self.get_parameter(
            'target_frame'
        ).get_parameter_value().string_value
        self.base_frame = self.get_parameter(
            'base_frame'
        ).get_parameter_value().string_value
        start_scanning_topic = self.get_parameter(
            'start_scanning_topic'
        ).get_parameter_value().string_value
        scanning_complete_topic = self.get_parameter(
            'scanning_complete_topic'
        ).get_parameter_value().string_value
        waypoint_arrived_topic = self.get_parameter(
            'waypoint_arrived_topic'
        ).get_parameter_value().string_value
        scan_required_topic = self.get_parameter(
            'scan_required_topic'
        ).get_parameter_value().string_value
        scan_reason_topic = self.get_parameter(
            'scan_reason_topic'
        ).get_parameter_value().string_value
        scan_complete_topic = self.get_parameter(
            'scan_complete_topic'
        ).get_parameter_value().string_value
        self.max_scan_stations = self.get_parameter(
            'max_scan_stations'
        ).get_parameter_value().integer_value
        self.min_scan_separation = self.get_parameter(
            'min_scan_separation_m'
        ).get_parameter_value().double_value
        self.min_scan_separation_floor = self.get_parameter(
            'min_scan_separation_floor_m'
        ).get_parameter_value().double_value
        self.openness_radius = self.get_parameter(
            'openness_radius_m'
        ).get_parameter_value().double_value
        self.min_openness = self.get_parameter(
            'min_openness'
        ).get_parameter_value().double_value
        self.centrality_scale = self.get_parameter(
            'centrality_scale_m'
        ).get_parameter_value().double_value
        self.max_leg_travel = self.get_parameter(
            'max_leg_travel_m'
        ).get_parameter_value().double_value
        self.travel_grid_resolution = self.get_parameter(
            'travel_grid_resolution_m'
        ).get_parameter_value().double_value
        self.landmark_range = self.get_parameter(
            'landmark_range_m'
        ).get_parameter_value().double_value
        self.landmark_ray_count = self.get_parameter(
            'landmark_ray_count'
        ).get_parameter_value().integer_value
        self.min_shared_view_fraction = self.get_parameter(
            'min_shared_view_fraction'
        ).get_parameter_value().double_value
        self.min_shared_landmark_extent = self.get_parameter(
            'min_shared_landmark_extent_m'
        ).get_parameter_value().double_value
        self.min_shared_landmark_spread = self.get_parameter(
            'min_shared_landmark_spread_m'
        ).get_parameter_value().double_value
        self.min_shared_bearing_sectors = self.get_parameter(
            'min_shared_bearing_sectors'
        ).get_parameter_value().integer_value
        self.landmark_sector_count = self.get_parameter(
            'landmark_sector_count'
        ).get_parameter_value().integer_value
        self.reference_scan_at_start = self.get_parameter(
            'reference_scan_at_start'
        ).get_parameter_value().bool_value
        self.candidate_spacing = self.get_parameter(
            'candidate_spacing_m'
        ).get_parameter_value().double_value
        self.max_station_candidates = self.get_parameter(
            'max_station_candidates'
        ).get_parameter_value().integer_value
        self.leg_timeout = self.get_parameter(
            'leg_timeout_sec'
        ).get_parameter_value().double_value
        self.scan_timeout = self.get_parameter(
            'scan_timeout_sec'
        ).get_parameter_value().double_value
        self.scan_settle = self.get_parameter(
            'scan_settle_sec'
        ).get_parameter_value().double_value
        self.scan_prompt_period = self.get_parameter(
            'scan_prompt_period_sec'
        ).get_parameter_value().double_value

        if self.max_scan_stations <= 0:
            raise ValueError('max_scan_stations must be greater than zero')
        if self.centrality_scale <= 0.0:
            raise ValueError('centrality_scale_m must be greater than zero')
        if self.max_leg_travel <= 0.0:
            raise ValueError('max_leg_travel_m must be greater than zero')
        if self.travel_grid_resolution <= 0.0:
            raise ValueError(
                'travel_grid_resolution_m must be greater than zero'
            )
        if self.landmark_ray_count <= 0:
            raise ValueError('landmark_ray_count must be greater than zero')
        if self.landmark_sector_count <= 0:
            raise ValueError('landmark_sector_count must be greater than zero')
        if self.min_scan_separation > self.max_leg_travel:
            raise ValueError(
                'min_scan_separation_m cannot exceed max_leg_travel_m: no '
                'station could be both far enough from the last one and '
                'within reach of it'
            )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.goal_publisher = self.create_publisher(PoseStamped, goal_topic, 10)
        self.status_publisher = self.create_publisher(String, status_topic, 10)
        self.scan_required_publisher = self.create_publisher(
            Bool,
            scan_required_topic,
            10,
        )
        self.scan_reason_publisher = self.create_publisher(
            String,
            scan_reason_topic,
            10,
        )
        self.scanning_complete_publisher = self.create_publisher(
            Bool,
            scanning_complete_topic,
            10,
        )

        self.create_subscription(
            OccupancyGrid,
            self.map_topic,
            self.map_callback,
            1,
        )
        self.create_subscription(
            Bool,
            start_scanning_topic,
            self.start_scanning_callback,
            10,
        )
        self.create_subscription(
            String,
            waypoint_arrived_topic,
            self.waypoint_arrived_callback,
            10,
        )
        self.create_subscription(
            Bool,
            scan_complete_topic,
            self.scan_complete_callback,
            10,
        )

        self.latest_map = None
        # None until the mission asks us to scan. Then a list of remaining
        # (x, y, yaw) stations; empty list means scanning finished.
        self.stations = None
        # Registration report per remaining station, same order as
        # self.stations: how much structure it shares with the station (or
        # start pose) before it. Popped alongside the stations.
        self.station_overlaps = None
        # 'driving' (heading to the station) or 'scanning' (parked in the
        # SCAN state, waiting for the operator to release it to the next
        # station).
        self.phase = None
        self.phase_since = 0.0
        self.last_prompt = 0.0
        self.arrived = False
        self.finished = False

        self.timer = self.create_timer(1.0, self.tick)
        self.get_logger().info(
            'Scan planner ready; waiting for the mission to finish exploring. '
            f'stations<={self.max_scan_stations}, '
            f'separation>={self.min_scan_separation:.1f}m, '
            f'travel per leg<={self.max_leg_travel:.1f}m, '
            f'shared view>={self.min_shared_view_fraction:.0%} over structure '
            f'>={self.min_shared_landmark_extent:.1f}m x '
            f'{self.min_shared_landmark_spread:.1f}m in '
            f'>={self.min_shared_bearing_sectors} bearing sector(s)'
        )

    # ---- inputs -------------------------------------------------------

    def map_callback(self, grid):
        self.latest_map = grid

    def start_scanning_callback(self, message):
        if not message.data or self.stations is not None or self.finished:
            return
        if self.latest_map is None:
            self.publish_status('cannot pick scan stations yet: no map received')
            return
        self.stations = self.select_scan_stations(self.latest_map)
        if not self.stations:
            self.publish_status(
                'no suitable scan vantage found; scanning phase is a no-op'
            )
            self.report_complete()
            return
        self.publish_status(
            f'scan phase: {len(self.stations)} station(s) chosen from the map, '
            f'each within {self.max_leg_travel:.1f}m of walking from the last '
            'and sharing enough structure with it to register'
        )
        for index, report in enumerate(self.station_overlaps or [], start=1):
            self.publish_status(f'  station {index}: {describe_overlap(report)}')
        self.begin_next_leg()

    def waypoint_arrived_callback(self, _message):
        if self.stations is not None and self.phase == 'driving':
            self.arrived = True

    def scan_complete_callback(self, message):
        if message.data and self.phase == 'scanning':
            self.publish_status(
                'operator released the robot; moving to the next station'
            )
            self.pop_station()
            self.begin_next_leg()

    # ---- station scoring ----------------------------------------------

    def select_scan_stations(self, grid):
        """Pick the chain of scan stations for the finished map.

        Also fills in ``self.station_overlaps`` with the registration report
        for each station, so the operator sees what Perspective will have to
        work with before the robot walks anywhere.
        """
        self.station_overlaps = []
        width = grid.info.width
        height = grid.info.height
        resolution = grid.info.resolution
        origin_x = grid.info.origin.position.x
        origin_y = grid.info.origin.position.y
        if width == 0 or height == 0:
            return []

        data = np.asarray(grid.data, dtype=np.int16).reshape((height, width))
        free = data == FREE
        occupied = data == OCCUPIED
        if not free.any() or not occupied.any():
            return []

        radius_cells = max(1, int(round(self.openness_radius / resolution)))
        openness = box_fraction(free, radius_cells)

        occ_ys, occ_xs = np.nonzero(occupied)
        structure_x = origin_x + (occ_xs.mean() + 0.5) * resolution
        structure_y = origin_y + (occ_ys.mean() + 0.5) * resolution

        candidate = free & (openness >= self.min_openness)
        cand_ys, cand_xs = np.nonzero(candidate)
        if cand_ys.size == 0:
            return []

        world_x = origin_x + (cand_xs + 0.5) * resolution
        world_y = origin_y + (cand_ys + 0.5) * resolution
        dist = np.hypot(world_x - structure_x, world_y - structure_y)
        centrality = np.exp(-dist / self.centrality_scale)
        scores = openness[cand_ys, cand_xs] * centrality

        order = np.argsort(scores)[::-1]
        yaw_to_structure = np.arctan2(
            structure_y - world_y,
            structure_x - world_x,
        )

        # Thin the ranked cells to one per candidate_spacing bucket:
        # raycasting every free cell on a large map would be wasteful, and
        # neighbouring cells see almost the same structure anyway. The
        # shortlist deliberately covers the whole map rather than only the
        # best-scoring corner of it - the chain is anchored wherever the
        # robot happens to be standing, so a shortlist clustered around the
        # highest-scoring region can sit entirely outside the travel cap.
        # The per-step cost is bounded in next_station instead.
        bucket = max(1, int(round(self.candidate_spacing / resolution)))
        shortlist = []
        claimed = set()
        for index in order:
            key = (int(cand_ys[index]) // bucket, int(cand_xs[index]) // bucket)
            if key in claimed:
                continue
            claimed.add(key)
            shortlist.append(
                (
                    float(world_x[index]),
                    float(world_y[index]),
                    float(yaw_to_structure[index]),
                    (int(cand_ys[index]), int(cand_xs[index])),
                )
            )

        travel_factor = max(
            1, int(round(self.travel_grid_resolution / resolution))
        )
        coarse_free = coarsen(free, travel_factor)
        coarse_resolution = resolution * travel_factor

        landmark_cache = {}

        def landmarks_at(cell):
            if cell not in landmark_cache:
                landmark_cache[cell] = visible_landmarks(
                    free,
                    occupied,
                    cell,
                    resolution,
                    self.landmark_range,
                    self.landmark_ray_count,
                )
            return landmark_cache[cell]

        # Where the chain starts. The robot's current pose is the "last
        # target" the first station is measured against; with a reference
        # scan at the start pose it also has to share landmarks with it.
        previous_cell = None
        start = self.robot_position()
        if start is not None:
            start_cell = (
                math.floor((start[1] - origin_y) / resolution),
                math.floor((start[0] - origin_x) / resolution),
            )
            if (
                0 <= start_cell[0] < height
                and 0 <= start_cell[1] < width
            ):
                previous_cell = start_cell
        if previous_cell is None:
            self.publish_status(
                'no robot pose on the map: the first scan station cannot be '
                'held to the travel cap, so it is chosen on map score alone'
            )

        stations = []
        while len(stations) < self.max_scan_stations:
            # The overlap gate applies between consecutive scans. It only
            # applies to the very first station when a reference scan was
            # taken at the start pose - otherwise there is no earlier cloud
            # for it to register against.
            check_overlap = bool(stations) or (
                self.reference_scan_at_start and previous_cell is not None
            )
            picked = self.next_station(
                shortlist,
                stations,
                previous_cell,
                coarse_free,
                coarse_resolution,
                travel_factor,
                landmarks_at,
                width,
                resolution,
                check_overlap=check_overlap,
            )
            if picked is None and not stations and check_overlap:
                # The gate must never turn the whole scan phase into a no-op:
                # a lone scan has nothing to register against anyway, so take
                # the best reachable vantage and say so.
                self.publish_status(
                    'no vantage shares enough structure with the reference '
                    'scan at the start pose; taking the best reachable one '
                    'anyway and flagging it - this first cloud may have to be '
                    'registered to the reference scan by hand'
                )
                picked = self.next_station(
                    shortlist,
                    stations,
                    previous_cell,
                    coarse_free,
                    coarse_resolution,
                    travel_factor,
                    landmarks_at,
                    width,
                    resolution,
                    check_overlap=False,
                )
                if picked is not None:
                    picked[2]['note'] = (
                        'overlap with the reference scan is below the '
                        'registration minimum'
                    )
            if picked is None:
                break
            station, cell, report = picked
            stations.append(station)
            self.station_overlaps.append(report)
            previous_cell = cell

        return stations

    def next_station(
        self,
        shortlist,
        stations,
        previous_cell,
        coarse_free,
        coarse_resolution,
        travel_factor,
        landmarks_at,
        width,
        resolution,
        check_overlap,
    ):
        """Best next link in the chain, or None if nothing qualifies.

        Returns ``(station, cell, report)``. Candidates are filtered by
        travel distance from ``previous_cell`` and by shared-landmark
        overlap with it; among those that pass, the highest map score wins
        (the shortlist is already in score order). The spacing floor is
        relaxed rather than giving up, because a closer station that
        registers is worth more than a well-spread one that does not.
        """
        if not shortlist:
            return None
        if previous_cell is None:
            # No pose fix and no earlier station: fall back to the old
            # behaviour for the first pick only.
            x, y, yaw, cell = shortlist[0]
            return (x, y, yaw), cell, {'note': 'first station, no pose fix'}

        travel_start = nearest_free_cell(
            coarse_free,
            (previous_cell[0] // travel_factor, previous_cell[1] // travel_factor),
            max(1, int(round(2.0 / coarse_resolution))),
        )
        if travel_start is None:
            self.publish_status(
                'no free space around the last scan station, so no reachable '
                'next station could be found'
            )
            return None
        distances = free_space_distances(
            coarse_free,
            travel_start,
            coarse_resolution,
            self.max_leg_travel,
        )

        previous_landmarks = landmarks_at(previous_cell) if check_overlap else {}
        # Relaxation ladder for the spacing floor, never below the configured
        # floor so a "relaxed" station is still a worthwhile second vantage
        # rather than a near-duplicate of the last one.
        hard_floor = max(self.min_scan_separation_floor, self.candidate_spacing)
        floors = []
        for floor in (
            self.min_scan_separation,
            self.min_scan_separation * 0.5,
            hard_floor,
        ):
            floor = max(floor, hard_floor)
            if floor not in floors:
                floors.append(floor)
        best_attempt = None

        for floor in floors:
            # Candidates are in score order, so the cap spends the raycast
            # budget on the best vantages that are actually in reach.
            evaluated = 0
            for x, y, yaw, cell in shortlist:
                if any(
                    math.hypot(x - sx, y - sy) < floor
                    for sx, sy, _ in stations
                ):
                    continue
                travel = float(
                    distances[cell[0] // travel_factor, cell[1] // travel_factor]
                )
                if not math.isfinite(travel) or travel > self.max_leg_travel:
                    continue
                if travel < floor:
                    continue
                if not check_overlap:
                    return (
                        (x, y, yaw),
                        cell,
                        {'travel_m': travel, 'note': 'no earlier cloud to '
                                                     'register against'},
                    )
                if evaluated >= self.max_station_candidates:
                    break
                evaluated += 1
                extent, fraction, sectors, spread = shared_landmark_overlap(
                    landmarks_at(cell),
                    previous_landmarks,
                    width,
                    resolution,
                    self.landmark_sector_count,
                )
                report = {
                    'travel_m': travel,
                    'shared_fraction': fraction,
                    'shared_extent_m': extent,
                    'shared_spread_m': spread,
                    'shared_sectors': sectors,
                }
                if (
                    best_attempt is None
                    or fraction > best_attempt['shared_fraction']
                ):
                    best_attempt = report
                if (
                    fraction >= self.min_shared_view_fraction
                    and extent >= self.min_shared_landmark_extent
                    and spread >= self.min_shared_landmark_spread
                    and sectors >= self.min_shared_bearing_sectors
                ):
                    return (x, y, yaw), cell, report
            if floor != floors[-1]:
                self.publish_status(
                    f'no station {floor:.1f}m+ away shares enough structure '
                    'with the last one for cloud-to-cloud registration; '
                    'relaxing the spacing floor'
                )

        if best_attempt is None:
            self.publish_status(
                'no vantage left within '
                f'{self.max_leg_travel:.1f}m of walking from the last scan '
                'station; ending the scan chain here'
            )
        else:
            self.publish_status(
                'stopping the scan chain: the best remaining vantage within '
                f'{self.max_leg_travel:.1f}m of walking only manages '
                f'{describe_overlap(best_attempt)}, short of the required '
                f'{self.min_shared_view_fraction:.0%} overlap / '
                f'{self.min_shared_landmark_extent:.1f}m x '
                f'{self.min_shared_landmark_spread:.1f}m / '
                f'{self.min_shared_bearing_sectors} sector(s), so its cloud '
                'would likely not merge'
            )
        return None

    # ---- driving and scanning -----------------------------------------

    def pop_station(self):
        """Drop the current station, keeping its overlap report in step."""
        self.stations.pop(0)
        if self.station_overlaps:
            self.station_overlaps.pop(0)

    def begin_next_leg(self):
        if not self.stations:
            self.report_complete()
            return
        self.phase = 'driving'
        self.phase_since = time.monotonic()
        self.arrived = False
        self.publish_goal(self.stations[0])

    def tick(self):
        if self.stations is None or self.finished:
            return
        now = time.monotonic()
        if self.phase == 'driving':
            if self.arrived or self.at_station(self.stations[0]):
                self.trigger_scan()
            elif now - self.phase_since > self.leg_timeout:
                self.publish_status(
                    'drive to scan station timed out; skipping it. The next '
                    'station was chosen to overlap the one just skipped, so '
                    'check the registration of the pair either side of it'
                )
                self.pop_station()
                self.begin_next_leg()
        elif self.phase == 'scanning':
            if self.scan_timeout > 0.0 and now - self.phase_since > self.scan_timeout:
                self.publish_status(
                    'scan station timed out waiting for the operator; skipping it'
                )
                self.pop_station()
                self.begin_next_leg()
            elif (
                self.scan_prompt_period > 0.0
                and now - self.last_prompt >= self.scan_prompt_period
            ):
                self.last_prompt = now
                self.publish_status(
                    'SCAN: parked at the vantage; waiting for the operator to '
                    'release the robot to the next scan location'
                )

    def trigger_scan(self):
        if self.phase == 'scanning':
            return
        self.phase = 'scanning'
        self.phase_since = time.monotonic()
        self.last_prompt = self.phase_since
        x, y, _ = self.stations[0]
        overlap = ''
        if self.station_overlaps:
            overlap = f' Registration: {describe_overlap(self.station_overlaps[0])}.'
        reason = String()
        reason.data = (
            f'SCAN: parked at vantage x={x:.2f}, y={y:.2f} '
            f'({len(self.stations)} station(s) remaining).{overlap} Waiting '
            'for the operator to release the robot to the next scan location.'
        )
        self.scan_reason_publisher.publish(reason)
        self.scan_required_publisher.publish(Bool(data=True))
        self.publish_status(reason.data)

    def report_complete(self):
        self.finished = True
        self.stations = []
        self.station_overlaps = []
        self.phase = None
        self.scanning_complete_publisher.publish(Bool(data=True))
        self.publish_status('scan phase complete')

    def at_station(self, station):
        pose = self.robot_position()
        if pose is None:
            return False
        return math.hypot(station[0] - pose[0], station[1] - pose[1]) <= 1.0

    def robot_position(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                self.base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.25),
            )
        except TransformException:
            return None
        translation = transform.transform.translation
        return translation.x, translation.y

    def publish_goal(self, station):
        goal = PoseStamped()
        goal.header.frame_id = self.target_frame
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = station[0]
        goal.pose.position.y = station[1]
        (
            goal.pose.orientation.x,
            goal.pose.orientation.y,
            goal.pose.orientation.z,
            goal.pose.orientation.w,
        ) = quaternion_from_yaw(station[2])
        self.goal_publisher.publish(goal)
        self.publish_status(
            f'driving to scan station x={station[0]:.2f}, y={station[1]:.2f}'
        )

    def publish_status(self, message):
        status = String()
        status.data = message
        self.status_publisher.publish(status)
        self.get_logger().info(message)


def main(args=None):
    rclpy.init(args=args)
    node = ScanPlanner()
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
