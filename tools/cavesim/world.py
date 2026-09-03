"""A procedural 2.5D cave, and the ground truth to score a run against.

The world is deliberately 2.5D -- a floor height, a ceiling height and a
solid/open mask -- rather than a full 3D voxel volume. That is not a
shortcut: the mission's map *is* a 2D occupancy grid with a height band, so
a world with vertical passages or overhangs would be unrepresentable by the
thing under test, and any score it produced would be measuring the
representation rather than the planner. Culverts, mines and single-level
caves are exactly what this models.

Everything here is generated from noise, so a run is reproducible from a
seed and the ground truth is known exactly: we know which cells are really
open, which is what makes coverage and phantom-free-space measurable.
"""
import numpy as np


def smooth_noise(shape, scale, rng, passes=3):
    """Value noise: white noise at 1/scale resolution, smoothed up to size."""
    coarse = (
        max(2, int(np.ceil(shape[0] / scale))),
        max(2, int(np.ceil(shape[1] / scale))),
    )
    field = rng.random(coarse, dtype=np.float32)
    field = np.kron(field, np.ones((int(scale), int(scale)), dtype=np.float32))
    field = field[:shape[0], :shape[1]]
    if field.shape != tuple(shape):
        pad = ((0, shape[0] - field.shape[0]), (0, shape[1] - field.shape[1]))
        field = np.pad(field, pad, mode='edge')
    for _ in range(passes):
        field = box_blur(field, 3)
    low, high = float(field.min()), float(field.max())
    return (field - low) / (high - low + 1e-9)


def box_blur(field, radius):
    """Separable box blur with edge padding. Repeated, this approximates a
    Gaussian, which is all the noise here needs and costs no dependency."""
    kernel = np.ones(2 * radius + 1, dtype=np.float32) / (2 * radius + 1)
    padded = np.pad(field, ((radius, radius), (0, 0)), mode='edge')
    field = np.apply_along_axis(
        lambda column: np.convolve(column, kernel, mode='valid'), 0, padded)
    padded = np.pad(field, ((0, 0), (radius, radius)), mode='edge')
    return np.apply_along_axis(
        lambda row: np.convolve(row, kernel, mode='valid'), 1, padded)


class Cave:
    """A generated site. All heights are metres above the world z origin."""

    def __init__(self, open2d, floor, ceiling, rubble, resolution,
                 origin_x, origin_y, start_xy):
        self.open2d = open2d
        self.floor = floor
        self.ceiling = ceiling
        self.rubble = rubble
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.start_xy = start_xy

    @property
    def shape(self):
        return self.open2d.shape

    def cells(self, x, y):
        """World metres -> (row, col) integer cells, clipped to the grid."""
        col = np.floor((x - self.origin_x) / self.resolution).astype(np.int32)
        row = np.floor((y - self.origin_y) / self.resolution).astype(np.int32)
        height, width = self.open2d.shape
        inside = (row >= 0) & (row < height) & (col >= 0) & (col < width)
        return np.clip(row, 0, height - 1), np.clip(col, 0, width - 1), inside

    def solid(self, x, y, z):
        """True where a point is inside rock, rubble, floor or ceiling."""
        row, col, inside = self.cells(x, y)
        open_here = self.open2d[row, col] & inside
        floor = self.floor[row, col] + self.rubble[row, col]
        ceiling = self.ceiling[row, col]
        return (~open_here) | (z < floor) | (z > ceiling)

    def traversable(self):
        """Cells a robot could actually stand in: open, and tall enough."""
        headroom = self.ceiling - (self.floor + self.rubble)
        return self.open2d & (headroom > 0.8) & (self.rubble < 0.25)

    def floor_at(self, x, y):
        row, col, _ = self.cells(np.asarray(x), np.asarray(y))
        return self.floor[row, col]


def generate(seed=0, size_m=44.0, resolution=0.1, walkers=4, steps=260):
    """Carve a connected passage network out of solid rock.

    Random-walk carving rather than thresholded 3D noise: noise alone gives
    disconnected swiss cheese, and an exploration benchmark needs somewhere
    to actually go. The walkers wander with momentum and a noise-modulated
    radius, which produces the thing that makes caves interesting to
    explore -- corridors that open into chambers and branch at junctions.
    """
    rng = np.random.default_rng(seed)
    cells = int(round(size_m / resolution))
    shape = (cells, cells)
    open2d = np.zeros(shape, dtype=bool)

    centre = cells // 2
    rows, cols = np.ogrid[:cells, :cells]
    radius_noise = smooth_noise(shape, 40, rng)

    for walker in range(walkers):
        row = float(centre)
        col = float(centre)
        angle = rng.uniform(0.0, 2.0 * np.pi)
        for step in range(steps):
            angle += rng.normal(0.0, 0.28)
            row += np.sin(angle) * 1.6
            col += np.cos(angle) * 1.6
            row = float(np.clip(row, 30, cells - 31))
            col = float(np.clip(col, 30, cells - 31))
            r_cell, c_cell = int(row), int(col)
            # Passage half-width 0.9 m to 2.6 m, wandering with the noise.
            width = 9.0 + 17.0 * radius_noise[r_cell, c_cell]
            if step % 55 == 0:
                width *= 2.2          # a chamber every so often
            disc = (rows - r_cell) ** 2 + (cols - c_cell) ** 2 <= width ** 2
            open2d |= disc

    floor = (smooth_noise(shape, 60, rng) - 0.5) * 0.30
    ceiling = floor + 1.6 + smooth_noise(shape, 45, rng) * 2.4

    # Stuff on the ground: the case the mission actually meets. Blobs of
    # rubble in the obstacle band, sparse enough to walk between.
    rubble_field = smooth_noise(shape, 12, rng)
    rubble = np.where(rubble_field > 0.74,
                      (rubble_field - 0.74) * 3.4, 0.0).astype(np.float32)
    rubble[~open2d] = 0.0

    origin = -size_m / 2.0
    return Cave(open2d, floor.astype(np.float32), ceiling.astype(np.float32),
                rubble, resolution, origin, origin, (0.0, 0.0))
