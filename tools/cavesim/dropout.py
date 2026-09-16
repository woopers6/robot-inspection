"""Missing returns -- the failure mode that actually moves frontiers.

Spot's depth is projector-assisted stereo, and its dominant error is not a
perturbed range but an absent one: textureless rock, glancing incidence,
wet or specular surfaces and anything past the projector's reach simply
return nothing. In the mission that is not a small error, it is a different
code path -- ``free_ray_endpoints`` turns a no-return into a ray that
*clears* cells out to the sensing horizon. Gaussian noise on valid returns
never enters that branch, which is why this model drops pixels instead of
jittering them.

Two properties matter and neither is available from independent noise:

* it is **biased** -- specific surfaces fail, not random pixels;
* it is **spatially correlated** -- a whole wall drops out at once, which
  is what opens a phantom corridor for the planner to charge at.

EVERY NUMBER BELOW IS A GUESS. Nothing here has been fitted to a robot.
Calibrate against recorded field captures before believing any absolute
result; until then use ``randomised`` and treat the spread, not the mean,
as the answer.
"""
from dataclasses import dataclass

import numpy as np

from .world import box_blur


@dataclass
class DropoutModel:
    base_rate: float = 0.06          # GUESS: baseline no-return fraction
    range_rate: float = 0.28         # GUESS: extra dropout at full range
    incidence_rate: float = 0.55     # GUESS: extra dropout at grazing angles
    correlation_px: int = 3          # GUESS: blob radius, in pixels
    calibrated: bool = False

    @classmethod
    def perfect(cls):
        """No dropout at all -- the sim a naive depth renderer would give you."""
        return cls(0.0, 0.0, 0.0, 1)

    @classmethod
    def randomised(cls, rng):
        """Domain randomisation over the axis that matters.
        small change
        Randomising Gaussian sigma buys robustness to depth precision, which
        a 10 cm occupancy grid throws away. Randomising dropout rate and
        correlation length buys robustness on the axis that moves frontier
        cells, and it is the honest way to train before a corpus exists.
        """
        return cls(
            base_rate=float(rng.uniform(0.0, 0.20)),
            range_rate=float(rng.uniform(0.05, 0.55)),
            incidence_rate=float(rng.uniform(0.10, 0.85)),
            correlation_px=int(rng.integers(1, 9)),
        )

    def apply(self, depth, max_range, rng):
        """Zero out the pixels that would not have returned."""
        if self.base_rate <= 0 and self.range_rate <= 0 and self.incidence_rate <= 0:
            return depth
        probability = self.probability(depth, max_range)
        field = correlated_field(depth.shape, self.correlation_px, rng)
        dropped = field < probability
        out = depth.copy()
        out[dropped] = 0.0
        return out

    def probability(self, depth, max_range):
        """Per-pixel P(no return), from range and apparent surface slant."""
        valid = depth > 0.0
        reach = np.where(valid, depth / max_range, 0.0)
        # Depth gradient stands in for incidence angle: on a plane, a steep
        # gradient means a grazing view, which is where stereo gives up. It
        # costs no surface normals and captures the right dependence.
        gradient = np.zeros_like(depth)
        gradient[:, 1:-1] = np.abs(depth[:, 2:] - depth[:, :-2]) / 2.0
        gradient[1:-1, :] += np.abs(depth[2:, :] - depth[:-2, :]) / 2.0
        slant = np.clip(gradient / 0.30, 0.0, 1.0)
        probability = (
            self.base_rate
            + self.range_rate * reach ** 2
            + self.incidence_rate * slant
        )
        return np.where(valid, np.clip(probability, 0.0, 1.0), 0.0)


def correlated_field(shape, correlation_px, rng):
    """Uniform-ish noise with a spatial correlation length, in [0, 1]."""
    field = rng.random(shape, dtype=np.float32)
    if correlation_px > 1:
        field = box_blur(field, int(correlation_px))
        low, high = float(field.min()), float(field.max())
        field = (field - low) / (high - low + 1e-9)
    return field
