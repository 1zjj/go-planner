"""Small model helpers used by the planner; vendor import logic stays offline."""

import hashlib
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

from .paths import MODELS

PREFIXES=('FL','FR','RL','RR')
GENERATED=MODELS


def transform(element):
    value=np.eye(4)
    if element is not None:
        value[:3,3]=np.fromstring(element.get('xyz','0 0 0'),sep=' ')
        rotation=Rotation.from_euler('xyz',np.fromstring(element.get('rpy','0 0 0'),sep=' '))
        value[:3,:3]=rotation.as_matrix() if hasattr(rotation,'as_matrix') else rotation.as_dcm()
    return value


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
