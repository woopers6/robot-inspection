"""One exploration episode: plan a goal, walk to it, map on the way, repeat.

The robot is moved the way the field system actually moves it. It commands
an SE2 goal and Spot's firmware walks there, avoiding obstacles locally, so
here the body follows a shortest path through *ground-truth* traversable
space -- not through the map, which is exactly the point: when the map is
wrong the robot finds out by walking into the truth.

Mapping happens en route, not only at the goal, because that is where most
of a real map comes from.
"""
from collections import deque
import math

import numpy as np

from . import frontier, pipeline, realcode


def bfs_path(cave, start_cell, goal_cell):
    """Shortest path over truly traversable cells, or the closest reachable."""
    traversable = cave.traversable()
    height, width = traversable.shape
    if not traversable[start_cell]:
        start_cell = nearest_true(traversable, start_cell, 40)
        if start_cell is None:
            return []
    came_from = {start_cell: None}
    queue = deque([start_cell])
    best_cell = start_cell
    best_distance = (start_cell[0] - goal_cell[0]) ** 2 + \
                    (start_cell[1] - goal_cell[1]) ** 2
    while queue:
        cell = queue.popleft()
        if cell == goal_cell:
            best_cell = cell
            break
        distance = (cell[0] - goal_cell[0]) ** 2 + (cell[1] - goal_cell[1]) ** 2
        if distance < best_distance:
            best_distance, best_cell = distance, cell
        row, col = cell
        for drow, dcol in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nxt = (row + drow, col + dcol)
            if (0 <= nxt[0] < height and 0 <= nxt[1] < width
                    and nxt not in came_from and traversable[nxt]):
                came_from[nxt] = cell
                queue.append(nxt)

    path = []
    cell = best_cell
    while cell is not None:
        path.append(cell)
        cell = came_from[cell]
    return path[::-1]


def nearest_true(mask, cell, max_radius):
    height, width = mask.shape
    for radius in range(1, max_radius):
        for drow in range(-radius, radius + 1):
            for dcol in range(-radius, radius + 1):
                if max(abs(drow), abs(dcol)) != radius:
                    continue
                candidate = (cell[0] + drow, cell[1] + dcol)
                if (0 <= candidate[0] < height and 0 <= candidate[1] < width
                        and mask[candidate]):
                    return candidate
    return None


def run_episode(cave, rig, params, dropout, score_fn, seed=0, max_goals=25,
                observe_spacing_m=0.8, progress=None):
    """Explore until the planner runs out of frontiers or the goal budget ends."""
    rng = np.random.default_rng(seed)
    integrator = realcode.new_integrator(params.map_resolution)
    integrator.padding = params.map_padding

    start_x, start_y = cave.start_xy
    home = (start_x, start_y)
    pose = [start_x, start_y, 0.0]
    travel_m = 0.0
    lures = 0
    goals_taken = 0

    pipeline.observe(cave, rig, tuple(pose), params, dropout, rng, integrator)

    for _ in range(max_goals):
        view = frontier.candidates(
            integrator.grid, integrator.grid_min_x, integrator.grid_min_y,
            params.map_resolution, tuple(pose), home, params,
        )
        if len(view) == 0:
            break
        scores = np.asarray(score_fn(view.features), dtype=np.float32)
        goal = view.goals[int(np.argmax(scores))]
        goals_taken += 1

        start_cell = cell_of(cave, pose[0], pose[1])
        goal_cell = cell_of(cave, goal[0], goal[1])
        path = bfs_path(cave, start_cell, goal_cell)
        if len(path) < 2:
            # The map said this was reachable free space and truth disagrees,
            # with the robot already as close as it can get. A real robot is
            # not frozen here -- it is standing somewhere new, looking at the
            # wall that is really there. Turn and look, so the map learns what
            # the walk would have taught it. Without this the same impossible
            # goal wins every tick and the episode deadlocks.
            lures += 1
            pose[2] += math.pi / 2.0
            pipeline.observe(cave, rig, tuple(pose), params, dropout,
                             rng, integrator)
            continue

        since_observation = 0.0
        for index in range(1, len(path)):
            previous = world_of(cave, path[index - 1])
            current = world_of(cave, path[index])
            hop = math.hypot(current[0] - previous[0], current[1] - previous[1])
            travel_m += hop
            since_observation += hop
            pose[2] = math.atan2(current[1] - pose[1], current[0] - pose[0]) \
                if hop > 1e-6 else pose[2]
            pose[0], pose[1] = current
            if since_observation >= observe_spacing_m or index == len(path) - 1:
                since_observation = 0.0
                pipeline.observe(cave, rig, tuple(pose), params, dropout,
                                 rng, integrator)

        # The map said this was reachable free space. Truth disagreed.
        if math.hypot(pose[0] - goal[0], pose[1] - goal[1]) > 1.0:
            lures += 1
        if progress is not None:
            progress(goals_taken, travel_m, integrator)

    return {
        'grid': integrator.grid,
        'grid_min_x': integrator.grid_min_x,
        'grid_min_y': integrator.grid_min_y,
        'resolution': params.map_resolution,
        'travel_m': travel_m,
        'goals': goals_taken,
        'phantom_lures': lures,
        'final_pose': tuple(pose),
    }


def cell_of(cave, x, y):
    return (int((y - cave.origin_y) / cave.resolution),
            int((x - cave.origin_x) / cave.resolution))


def world_of(cave, cell):
    return (cave.origin_x + (cell[1] + 0.5) * cave.resolution,
            cave.origin_y + (cell[0] + 0.5) * cave.resolution)
