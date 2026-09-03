"""Spot's five depth cameras, as a rig of poses and intrinsics.

THE EXTRINSICS AND INTRINSICS IN ``placeholder_rig`` ARE INVENTED. They are
plausible -- five cameras in a ring, pitched down, at standing height -- but
they are not Spot's. Nothing here has been measured against a robot.

Use ``Rig.from_fixture`` with a file captured off the real robot for any
result you intend to believe. The real pipeline never hardcodes extrinsics
either: it reads them from each shot's own transform snapshot, precisely
because they are not constants. A fixture captured from the robot and
refreshed after any payload remount is the sim's equivalent of that.
"""
from dataclasses import dataclass
import json
import math

import numpy as np


# Optical (+x right, +y down, +z forward) expressed in body (+x forward,
# +y left, +z up). This is a convention change, not a calibration.
OPTICAL_IN_BODY = np.array([
    [0.0, 0.0, 1.0],
    [-1.0, 0.0, 0.0],
    [0.0, -1.0, 0.0],
], dtype=np.float32)


def rotation_z(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32)


def rotation_y(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float32)


@dataclass
class Camera:
    name: str
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    rotation: np.ndarray      # world <- optical
    translation: np.ndarray   # camera origin in world


@dataclass
class CameraSpec:
    """A camera's mounting, in the body frame."""

    name: str
    bearing_deg: float
    pitch_down_deg: float
    height_m: float
    hfov_deg: float


# PLACEHOLDER. Five cameras spaced to ring the robot, pitched down the way a
# camera used for foot placement has to be. Replace via from_fixture().
PLACEHOLDER_SPECS = (
    CameraSpec('frontleft', 45.0, 26.0, 0.50, 74.0),
    CameraSpec('frontright', -45.0, 26.0, 0.50, 74.0),
    CameraSpec('left', 120.0, 22.0, 0.48, 74.0),
    CameraSpec('right', -120.0, 22.0, 0.48, 74.0),
    CameraSpec('back', 180.0, 22.0, 0.46, 74.0),
)


class Rig:
    """The five cameras, placeable at any body pose."""

    def __init__(self, specs, width, height, calibrated=False):
        self.specs = tuple(specs)
        self.width = int(width)
        self.height = int(height)
        self.calibrated = calibrated

    @classmethod
    def placeholder(cls, decimate=4):
        """Spot's native depth is 424x240; decimate trades rays for speed."""
        return cls(PLACEHOLDER_SPECS, 424 // decimate, 240 // decimate)

    @classmethod
    def from_fixture(cls, path):
        """Load a rig captured from the robot. See tools/cavesim/README.md."""
        with open(path, encoding='utf-8') as handle:
            data = json.load(handle)
        specs = [CameraSpec(**spec) for spec in data['cameras']]
        return cls(specs, data['width'], data['height'], calibrated=True)

    def intrinsics(self, spec):
        cx = self.width / 2.0
        cy = self.height / 2.0
        fx = (self.width / 2.0) / math.tan(math.radians(spec.hfov_deg) / 2.0)
        return fx, fx, cx, cy

    def cameras(self, body_x, body_y, body_yaw, ground_z):
        """Place every camera in the world for a given body pose."""
        placed = []
        for spec in self.specs:
            fx, fy, cx, cy = self.intrinsics(spec)
            rotation = (
                rotation_z(body_yaw + math.radians(spec.bearing_deg))
                @ rotation_y(math.radians(spec.pitch_down_deg))
                @ OPTICAL_IN_BODY
            )
            translation = np.array(
                [body_x, body_y, ground_z + spec.height_m], dtype=np.float32)
            placed.append(Camera(spec.name, self.width, self.height,
                                 fx, fy, cx, cy, rotation, translation))
        return placed
