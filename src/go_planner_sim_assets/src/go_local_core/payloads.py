"""Load canonical rigid payload geometry from go_local_description."""

import hashlib
import json

import numpy as np
import yaml

from go_local_description.paths import PAYLOADS

from .geometry import box, pose
from .scene import Payload


def _hash(value):
    encoded = json.dumps(value, sort_keys=True, separators=(',', ':'),
                         allow_nan=False).encode()
    return hashlib.sha256(encoded).hexdigest()


def payload_load(name, scale=1.0, mount_xyz=None, mount_rpy=None):
    data = yaml.safe_load(PAYLOADS.read_text())
    if name not in data:
        raise KeyError('Unknown payload model: ' + str(name))
    definition = data[name]
    scale = float(scale)
    if scale <= 0.0:
        raise ValueError('Scale must be positive')
    xyz = definition['mount_xyz'] if mount_xyz is None else mount_xyz
    rpy = definition.get('mount_rpy', [0, 0, 0]) if mount_rpy is None else mount_rpy
    parts = [
        box('payload/' + str(index), np.asarray(part['center']) * scale,
            np.asarray(part['size']) * scale, part.get('rpy', [0, 0, 0]),
            'payload')
        for index, part in enumerate(definition['parts'])
    ]
    identity_data = {
        'name': name,
        'scale': scale,
        'mount_xyz': list(xyz),
        'mount_rpy': list(rpy),
        'parts': definition['parts'],
    }
    if 'mass_kg' in definition:
        identity_data['mass_kg'] = float(definition['mass_kg']) * scale ** 3
    return Payload(name, parts, pose(xyz, rpy), _hash(identity_data),
                   float(definition.get('mass_kg', 0.0)) * scale ** 3)
