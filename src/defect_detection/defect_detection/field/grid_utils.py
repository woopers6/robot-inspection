"""Occupancy-grid helpers shared by the frontier and scan planners.

Both planners need the same thing: how far away is a cell *on foot*, going
around obstacles through space we have actually observed to be free. A
straight line is the wrong answer for a legged robot in a mapped site, and it
is badly wrong when the sensor is short-range, because most of the map is
unknown and a straight line happily crosses it.
"""
import heapq
import math

import numpy as np


def coarsen(mask, factor):
    """Block-reduce a boolean mask, keeping a block only if it is all True.

    Used to shrink the free-space mask before a travel-distance search: 20 m
    of Dijkstra over a 5 cm grid is a quarter-million cells, which is slow in
    Python and far finer than a distance cap needs. Requiring the whole block
    to be free is also the conservative choice - it keeps the path off cells
    that only partly clear the robot.
    """
    if factor <= 1:
        return mask
    height, width = mask.shape
    pad_y = (-height) % factor
    pad_x = (-width) % factor
    if pad_y or pad_x:
        mask = np.pad(mask, ((0, pad_y), (0, pad_x)), constant_values=False)
    blocks = mask.reshape(
        mask.shape[0] // factor, factor, mask.shape[1] // factor, factor
    )
    return blocks.all(axis=(1, 3))


def nearest_free_cell(free, cell, max_radius_cells):
    """The closest free cell to ``cell``, searching outwards ring by ring.

    The robot's own cell is often not marked free (it is standing there, so
    the camera never saw the floor under it), which would otherwise leave a
    travel search with nowhere to start.
    """
    height, width = free.shape
    y, x = cell
    for radius in range(max_radius_cells + 1):
        best = None
        best_distance = None
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if max(abs(dy), abs(dx)) != radius:
                    continue
                ny, nx = y + dy, x + dx
                if not (0 <= ny < height and 0 <= nx < width):
                    continue
                if not free[ny, nx]:
                    continue
                distance = dy * dy + dx * dx
                if best_distance is None or distance < best_distance:
                    best = (ny, nx)
                    best_distance = distance
        if best is not None:
            return best
    return None


def free_space_distances(free, start_cell, resolution, max_distance_m):
    """Walking distance from ``start_cell`` to every free cell, in metres.

    An 8-connected Dijkstra over free space only, so the result is travel
    distance around obstacles rather than a straight line through them, and
    an unreachable cell stays at infinity. Expansion stops at
    ``max_distance_m``, which is what keeps the search cheap.
    """
    height, width = free.shape
    distances = np.full((height, width), np.inf)
    start_y, start_x = start_cell
    if not (0 <= start_y < height and 0 <= start_x < width):
        return distances

    straight = resolution
    diagonal = resolution * math.sqrt(2.0)
    neighbours = (
        (-1, 0, straight), (1, 0, straight),
        (0, -1, straight), (0, 1, straight),
        (-1, -1, diagonal), (-1, 1, diagonal),
        (1, -1, diagonal), (1, 1, diagonal),
    )

    distances[start_y, start_x] = 0.0
    queue = [(0.0, start_y, start_x)]
    while queue:
        distance, y, x = heapq.heappop(queue)
        if distance > distances[y, x] or distance >= max_distance_m:
            continue
        for dy, dx, step in neighbours:
            ny, nx = y + dy, x + dx
            if not (0 <= ny < height and 0 <= nx < width):
                continue
            if not free[ny, nx]:
                continue
            candidate = distance + step
            if candidate <= max_distance_m and candidate < distances[ny, nx]:
                distances[ny, nx] = candidate
                heapq.heappush(queue, (candidate, ny, nx))
    return distances


def travel_distance_field(free, start_cell, resolution, max_distance_m,
                          coarse_resolution, start_search_m=2.0):
    """Walking distances on a coarsened copy of ``free``.

    Returns ``(distances, factor)``: the distance array on the coarse grid,
    and the block factor, so a caller can look a fine cell up with
    ``distances[y // factor, x // factor]``. Returns ``(None, factor)`` when
    there is no free space to start from.
    """
    factor = max(1, int(round(coarse_resolution / resolution)))
    coarse = coarsen(free, factor)
    coarse_resolution = resolution * factor
    start = nearest_free_cell(
        coarse,
        (start_cell[0] // factor, start_cell[1] // factor),
        max(1, int(round(start_search_m / coarse_resolution))),
    )
    if start is None:
        return None, factor
    return (
        free_space_distances(coarse, start, coarse_resolution, max_distance_m),
        factor,
    )


def lookup_travel_distances(distances, rows, cols, factor, radius=1):
    """Travel distance to each of many fine-grid cells, vectorized.

    Takes the best value in a small neighbourhood rather than each cell's own
    block. That matters for anything sitting on the edge of observed space -
    a frontier cell borders unknown space by definition, so its own coarse
    block is never entirely free and would always read as unreachable, even
    when the free cell right beside it is a short walk away.

    ``rows`` and ``cols`` are fine-grid indices; the result is an array of
    metres, infinite where nothing in the neighbourhood is reachable.
    """
    height, width = distances.shape
    base_y = np.asarray(rows, dtype=np.int64) // factor
    base_x = np.asarray(cols, dtype=np.int64) // factor
    best = np.full(base_y.shape, np.inf)
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            y = base_y + dy
            x = base_x + dx
            inside = (y >= 0) & (y < height) & (x >= 0) & (x < width)
            if not inside.any():
                continue
            candidate = np.full(base_y.shape, np.inf)
            candidate[inside] = distances[y[inside], x[inside]]
            best = np.minimum(best, candidate)
    return best


def lookup_travel_distance(distances, cell, factor, radius=1):
    """Travel distance to a single fine-grid ``(row, col)`` cell."""
    return float(
        lookup_travel_distances(
            distances, [cell[0]], [cell[1]], factor, radius
        )[0]
    )


def route_point(distances, cell, lookahead_m, radius=1):
    """The point ``lookahead_m`` along the walk from the start to ``cell``.

    ``distances`` is a travel_distance_field, so every reachable cell holds
    its walking distance from the start and stepping to the lowest
    neighbour follows the shortest route back. Walking that downhill from
    the goal until the distance falls to ``lookahead_m`` lands on the route
    itself - round a corner rather than through it.

    That is the point to hand the robot. A frontier goal is usually behind
    something, since that is why it is still unknown, and a legged robot
    given only the endpoint walks straight at it and stops against the
    corner in between. ``cell`` and the result are coarse-grid (row, col);
    returns None when the goal is not reachable.
    """
    height, width = distances.shape
    row, col = cell
    best = None
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            y, x = row + dy, col + dx
            if 0 <= y < height and 0 <= x < width and np.isfinite(distances[y, x]):
                if best is None or distances[y, x] < distances[best]:
                    best = (y, x)
    if best is None:
        return None
    y, x = best
    while distances[y, x] > lookahead_m:
        step = None
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dy == 0 and dx == 0:
                    continue
                ny, nx = y + dy, x + dx
                if (
                    0 <= ny < height and 0 <= nx < width
                    and distances[ny, nx] < distances[y, x]
                    and (step is None or distances[ny, nx] < distances[step])
                ):
                    step = (ny, nx)
        if step is None:
            break
        y, x = step
    return y, x


def inflate(mask, radius_cells):
    """Grow True cells by a disc of ``radius_cells``.

    Used to keep routes a body-width away from obstacles: a route through
    free cells can otherwise run one cell (10 cm) from a wall or a cone,
    which a legged robot a metre long cannot follow without touching it.
    """
    mask = np.asarray(mask, dtype=bool)
    radius = int(radius_cells)
    if radius <= 0 or not mask.any():
        return mask.copy()
    height, width = mask.shape
    grown = mask.copy()
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            if dy * dy + dx * dx > radius * radius or (dy == 0 and dx == 0):
                continue
            src = mask[max(0, -dy):height - max(0, dy), max(0, -dx):width - max(0, dx)]
            grown[max(0, dy):height - max(0, -dy), max(0, dx):width - max(0, -dx)] |= src
    return grown


def route_cells(distances, cell, radius=1):
    """The shortest route from the search start to ``cell``, start first.

    Follows ``distances`` downhill from the goal, the same way route_point
    does, but keeps every cell so a caller can choose where along the route
    to aim. Coarse-grid (row, col) pairs; empty when ``cell`` is unreachable.
    """
    height, width = distances.shape
    row, col = cell
    best = None
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            y, x = row + dy, col + dx
            if 0 <= y < height and 0 <= x < width and np.isfinite(distances[y, x]):
                if best is None or distances[y, x] < distances[best]:
                    best = (y, x)
    if best is None:
        return []
    path = [best]
    y, x = best
    while distances[y, x] > 0.0:
        step = None
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dy == 0 and dx == 0:
                    continue
                ny, nx = y + dy, x + dx
                if (
                    0 <= ny < height and 0 <= nx < width
                    and distances[ny, nx] < distances[y, x]
                    and (step is None or distances[ny, nx] < distances[step])
                ):
                    step = (ny, nx)
        if step is None:
            break
        y, x = step
        path.append(step)
    path.reverse()
    return path


def line_is_clear(walkable, start, end, skip_cells=0):
    """True when the straight line between two fine (row, col) cells stays on
    walkable cells.

    ``skip_cells`` ignores the first few cells from ``start``: the robot is
    often standing inside an obstacle's clearance margin (it walked up to
    something), and that must not make every direction look blocked.
    """
    y0, x0 = start
    y1, x1 = end
    steps = max(abs(y1 - y0), abs(x1 - x0))
    if steps == 0:
        return bool(walkable[y0, x0])
    height, width = walkable.shape
    for i in range(steps + 1):
        if i < skip_cells:
            continue
        y = int(round(y0 + (y1 - y0) * i / steps))
        x = int(round(x0 + (x1 - x0) * i / steps))
        if not (0 <= y < height and 0 <= x < width) or not walkable[y, x]:
            return False
    return True
