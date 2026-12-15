"""Ground-surface observations used by the mobile planner and collision model."""
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class TerrainPose:
    z: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0

    def __post_init__(self):
        if not np.all(np.isfinite([self.z, self.roll, self.pitch])):
            raise ValueError("Terrain pose must be finite")


class FlatTerrain:
    def __init__(self, z=0.0):
        self.z = float(z)

    def pose(self, x, y):
        del x, y
        return TerrainPose(self.z, 0.0, 0.0)


def fit_ground(points, x, y, radius=0.30, fallback=TerrainPose()):
    """Fit z=ax+by+c and return the body pose aligned to its normal."""
    p = np.asarray(points, dtype=float)
    if p.ndim != 2 or p.shape[1] != 3 or not np.all(np.isfinite(p)):
        raise ValueError("ground points must be finite Nx3")
    if len(p) < 3:
        return fallback
    mask = np.sum((p[:, :2] - [x, y]) ** 2, axis=1) <= float(radius) ** 2
    local = p[mask]
    if len(local) < 3:
        return fallback
    A = np.c_[local[:, 0], local[:, 1], np.ones(len(local))]
    a, b, c = np.linalg.lstsq(A, local[:, 2], rcond=None)[0]
    normal = np.array([-a, -b, 1.0])
    normal /= np.linalg.norm(normal)
    pitch = math.asin(float(np.clip(normal[0], -1.0, 1.0)))
    roll = math.atan2(float(-normal[1]), float(normal[2]))
    return TerrainPose(float(a * x + b * y + c), roll, pitch)
