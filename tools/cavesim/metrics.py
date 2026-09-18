"""Score a run against ground truth the simulator knows exactly.

Two numbers carry the weight:
test

``coverage`` -- of the ground a robot could really stand on inside the
exploration radius, how much did the map end up calling FREE. This is what
the mission is for.

``phantom_free`` -- of the cells the map calls FREE, how many are really
solid rock. This is the dropout failure made visible: a correlated blob of
missing returns clears a corridor through a wall that is not there, and the
planner will happily score it as a large nearby frontier and drive at it.
No amount of Gaussian range noise produces this, which is the whole reason
the dropout model drops pixels instead of jittering them.
"""
import numpy as np

from . import realcode


def evaluate(cave, result, exploration_radius_m):
    grid = result['grid']
    resolution = result['resolution']
    height, width = grid.shape

    cols, rows = np.meshgrid(np.arange(width), np.arange(height))
    world_x = result['grid_min_x'] + (cols + 0.5) * resolution
    world_y = result['grid_min_y'] + (rows + 0.5) * resolution

    cave_rows, cave_cols, inside = cave.cells(world_x, world_y)
    truth_open = cave.traversable()[cave_rows, cave_cols] & inside

    home_x, home_y = cave.start_xy
    within = ((world_x - home_x) ** 2 + (world_y - home_y) ** 2
              <= exploration_radius_m ** 2)

    mapped_free = grid == realcode.FREE
    mapped_occupied = grid == realcode.OCCUPIED

    reachable = truth_open & within
    covered = reachable & mapped_free
    phantom = mapped_free & within & ~truth_open

    cell_area = resolution ** 2
    return {
        'coverage': float(covered.sum() / max(1, reachable.sum())),
        'covered_m2': float(covered.sum() * cell_area),
        'reachable_m2': float(reachable.sum() * cell_area),
        'phantom_free': float(phantom.sum() / max(1, (mapped_free & within).sum())),
        'phantom_m2': float(phantom.sum() * cell_area),
        'occupied_cells': int(mapped_occupied.sum()),
        'travel_m': result['travel_m'],
        'goals': result['goals'],
        'phantom_lures': result['phantom_lures'],
        'm2_per_m_walked': float(covered.sum() * cell_area
                                 / max(1e-6, result['travel_m'])),
    }
