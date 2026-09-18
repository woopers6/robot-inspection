"""Frontier candidates, their features, and the one function RL replaces.

``select_frontier`` in the real planner does four separable things: find
frontier cells, cluster them, gate the clusters (reachable, far enough,
inside the exploration radius) and then *score* what survives. Only the
last of those is a judgement call -- the rest is bookkeeping that a policy
has no business relearning, and that gating is what keeps a bad policy from
proposing an unreachable or absurd goal.

So the seam is the scorer, and it is deliberately narrow:

    scores = score(features)      features: (N, F) float32
                                  scores:   (N,)  float32, highest wins
                                  test

``heuristic_scores`` is the shipping rule expressed through that seam, so a
learned scorer and the current planner see byte-identical inputs and the
comparison between them is honest.
"""
import math

import numpy as np

from . import realcode

FEATURE_NAMES = (
    'size_cells',        # 0  cluster size, in map cells
    'travel_m',          # 1  distance on foot through observed free space
    'straight_m',        # 2  straight-line distance
    'detour_ratio',      # 3  travel / straight: how far around a corner it is
    'from_home_m',       # 4  distance from the mission start pose
    'heading_cos',       # 5  cos(angle between robot heading and the cluster)
    'extent_m',          # 6  cluster bounding-box diagonal
    'unknown_touch',     # 7  mean unknown neighbours per frontier cell
)
FEATURE_COUNT = len(FEATURE_NAMES)


def heuristic_scores(features):
    """The shipping rule: size * exp(-travel / decay), decay from the launch file.

    Kept identical to ``infrastructure_planner.select_frontier`` so that any
    learned scorer is measured against the real baseline and not a
    convenient caricature of it.
    """
    return (features[:, 0] * np.exp(-features[:, 1] / heuristic_scores.decay)
            ).astype(np.float32)


heuristic_scores.decay = 4.0


class FrontierView:
    """Everything ``select_frontier`` computes, stopping short of scoring."""

    def __init__(self, features, goals, clusters):
        self.features = features
        self.goals = goals          # (N, 2) world x, y to drive to
        self.clusters = clusters

    def __len__(self):
        return len(self.goals)


def candidates(grid, grid_min_x, grid_min_y, resolution, robot, home, params):
    """Frontier clusters that survive the real planner's gates, with features.

    ``robot`` is (x, y, yaw); ``home`` is (x, y). Mirrors the structure of
    ``select_frontier`` -- same frontier definition, same clustering, same
    travel-distance field, same gates -- and returns what it would have
    scored instead of scoring it.
    """
    robot_x, robot_y, robot_yaw = robot
    height, width = grid.shape
    frontier = (grid == realcode.FREE) & realcode.unknown_adjacent(
        grid == realcode.UNKNOWN)
    if not frontier.any():
        return FrontierView(np.zeros((0, FEATURE_COUNT), np.float32),
                            np.zeros((0, 2), np.float32), [])

    unknown_neighbours = neighbour_count(grid == realcode.UNKNOWN)

    robot_cell = (
        math.floor((robot_y - grid_min_y) / resolution),
        math.floor((robot_x - grid_min_x) / resolution),
    )
    distances, factor = None, 1
    if 0 <= robot_cell[0] < height and 0 <= robot_cell[1] < width:
        horizon = (params.max_goal_travel if params.max_goal_travel > 0
                   else params.exploration_radius * 2.0)
        distances, factor = realcode.travel_distance_field(
            grid == realcode.FREE, robot_cell, resolution, horizon,
            params.travel_grid_resolution,
        )

    rows = []
    goals = []
    kept = []
    for cluster in realcode.cluster_cells(frontier):
        if len(cluster) < params.min_cluster_cells:
            continue
        cells = np.asarray(cluster, dtype=np.int64)      # columns are (x, y)
        cx = float(cells[:, 0].mean())
        cy = float(cells[:, 1].mean())
        world_x = grid_min_x + (cx + 0.5) * resolution
        world_y = grid_min_y + (cy + 0.5) * resolution
        from_home = math.hypot(world_x - home[0], world_y - home[1])
        if params.exploration_radius > 0.0 and from_home > params.exploration_radius:
            continue

        if distances is None:
            index = int(np.argmin((cells[:, 0] - cx) ** 2 + (cells[:, 1] - cy) ** 2))
            travel = math.hypot(world_x - robot_x, world_y - robot_y)
        else:
            cluster_distances = realcode.lookup_travel_distances(
                distances, cells[:, 1], cells[:, 0], factor)
            if not np.isfinite(cluster_distances).any():
                continue
            worthwhile = cluster_distances >= params.min_frontier_distance
            if params.max_goal_travel > 0.0:
                worthwhile &= cluster_distances <= params.max_goal_travel
            if not worthwhile.any():
                continue
            candidates_ = np.where(worthwhile, cluster_distances, np.inf)
            index = int(np.argmin(candidates_))
            travel = float(candidates_[index])
        if travel < params.min_frontier_distance:
            continue

        goal_x = grid_min_x + (int(cells[index, 0]) + 0.5) * resolution
        goal_y = grid_min_y + (int(cells[index, 1]) + 0.5) * resolution
        straight = max(1e-3, math.hypot(goal_x - robot_x, goal_y - robot_y))
        bearing = math.atan2(goal_y - robot_y, goal_x - robot_x)
        span_x = (cells[:, 0].max() - cells[:, 0].min() + 1) * resolution
        span_y = (cells[:, 1].max() - cells[:, 1].min() + 1) * resolution
        touch = float(unknown_neighbours[cells[:, 1], cells[:, 0]].mean())

        rows.append([
            float(len(cluster)),
            float(travel),
            float(straight),
            float(travel / straight),
            float(from_home),
            float(math.cos(bearing - robot_yaw)),
            float(math.hypot(span_x, span_y)),
            touch,
        ])
        goals.append([goal_x, goal_y])
        kept.append(cluster)

    if not rows:
        return FrontierView(np.zeros((0, FEATURE_COUNT), np.float32),
                            np.zeros((0, 2), np.float32), [])
    return FrontierView(np.asarray(rows, dtype=np.float32),
                        np.asarray(goals, dtype=np.float32), kept)


def neighbour_count(mask):
    """How many of the 8 neighbours of each cell are set."""
    padded = np.pad(mask.astype(np.int16), 1)
    total = np.zeros_like(mask, dtype=np.int16)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dx or dy:
                total += padded[1 + dy:1 + dy + mask.shape[0],
                                1 + dx:1 + dx + mask.shape[1]]
    return total
