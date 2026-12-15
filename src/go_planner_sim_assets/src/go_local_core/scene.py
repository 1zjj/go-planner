"""ROS-independent scene and payload value objects.

The online runtime only needs these types.  Scenario parsing and Gazebo world
generation deliberately remain in :mod:`go_local_sim` so the planner cannot
silently consume oracle geometry in sensor-driven profiles.
"""

from dataclasses import dataclass
from typing import Any, List, Optional

import numpy as np


@dataclass
class Payload:
    name: str
    parts: List[Any]
    mount: np.ndarray
    identity: str = ''
    mass_kg: float = 0.0


@dataclass
class Scene:
    name: str
    bounds: np.ndarray
    start: np.ndarray
    goal: np.ndarray
    obstacles: List[Any]
    payload: str
    event: Optional[Any] = None
    note: str = ''
    checkpoints: Optional[list] = None
    identity: str = ''
    config: Optional[dict] = None
