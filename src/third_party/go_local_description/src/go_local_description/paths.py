"""Resolve description resources without depending on the old workspace."""

import os
from pathlib import Path


def _root():
    override = os.environ.get('GO_LOCAL_DESCRIPTION_ROOT')
    if override:
        path = Path(override).expanduser().resolve()
        if not (path / 'models').is_dir():
            raise RuntimeError('GO_LOCAL_DESCRIPTION_ROOT has no models directory: ' + str(path))
        return path
    source = Path(__file__).resolve().parents[2]
    if (source / 'models').is_dir():
        return source
    try:
        import rospkg
        return Path(rospkg.RosPack().get_path('go_local_description')).resolve()
    except Exception as error:
        raise RuntimeError('Cannot locate go_local_description') from error


DESCRIPTION_ROOT = _root()
MODELS = DESCRIPTION_ROOT / 'models'
PAYLOADS = DESCRIPTION_ROOT / 'config' / 'payloads.yaml'
PLANNING_URDF = MODELS / 'go2w_piper.urdf'
GAZEBO_URDF = MODELS / 'go2w_piper_gazebo.urdf'
