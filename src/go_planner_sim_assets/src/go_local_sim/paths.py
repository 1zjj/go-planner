"""Resolve simulation and top-level scenario data."""

import os
from pathlib import Path


SIM_ROOT = Path(__file__).resolve().parents[2]


def scenario_root():
    override = os.environ.get('GO_LOCAL_SCENARIOS')
    if override:
        return Path(override).expanduser().resolve()
    for parent in Path(__file__).resolve().parents:
        candidate = parent / 'scenarios'
        if candidate.is_dir() and any(candidate.glob('task*/scene.yaml')):
            return candidate
    try:
        import rospkg
        candidate = Path(rospkg.RosPack().get_path('go_local_sim')) / 'scenarios'
        if candidate.is_dir():
            return candidate
    except Exception:
        pass
    raise RuntimeError('Cannot locate split scenario data; set GO_LOCAL_SCENARIOS')


SCENARIOS = scenario_root
