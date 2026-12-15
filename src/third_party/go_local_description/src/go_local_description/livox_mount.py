"""Load the single source of truth for the Go2W Mid-360 mount."""

from pathlib import Path

import numpy as np
import yaml

from .paths import DESCRIPTION_ROOT


MOUNT_CONFIG = DESCRIPTION_ROOT / 'config' / 'livox_mid360_mount.yaml'


def load_livox_mount(path=None):
    source = Path(path or MOUNT_CONFIG)
    data = yaml.safe_load(source.read_text(encoding='utf-8'))
    base = data['base_to_lidar']
    translation = np.asarray(base['xyz_m'], dtype=float)
    rotation = np.asarray(base['rotation_row_major'], dtype=float).reshape(3, 3)
    if translation.shape != (3,) or not np.isfinite(translation).all():
        raise ValueError('Invalid Mid-360 translation in ' + str(source))
    if not np.isfinite(rotation).all() or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-9):
        raise ValueError('Invalid Mid-360 rotation in ' + str(source))
    if not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-9):
        raise ValueError('Mid-360 rotation is not right handed in ' + str(source))
    return data


def base_transform_from_lidar(position,lidar_rotation,path=None,
                              translation=None,base_to_lidar_rotation=None):
    """Recover world->base from world->lidar and the canonical mount."""
    if translation is None or base_to_lidar_rotation is None:
        mount=load_livox_mount(path)['base_to_lidar']
        translation=np.asarray(mount['xyz_m'],float)
        base_to_lidar=np.asarray(mount['rotation_row_major'],float).reshape(3,3)
    else:
        translation=np.asarray(translation,float).reshape(3)
        base_to_lidar=np.asarray(base_to_lidar_rotation,float).reshape(3,3)
    lidar_rotation=np.asarray(lidar_rotation,float).reshape(3,3)
    base_rotation=lidar_rotation@base_to_lidar.T
    base_position=np.asarray(position,float).reshape(3)-base_rotation@translation
    return base_position,base_rotation

