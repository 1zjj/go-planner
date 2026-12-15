"""Minimal read-only STL/Collada vertex loader for collision envelopes.

Only vertex positions are required by the planner.  Keeping this parser small
removes an undeclared runtime dependency on trimesh from the original package.
Visual rendering remains the responsibility of RViz/Gazebo.
"""

from dataclasses import dataclass
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np


@dataclass
class VertexMesh:
    vertices: np.ndarray

    @property
    def is_empty(self):
        return not len(self.vertices)

    @property
    def bounds(self):
        return np.vstack((np.min(self.vertices,axis=0),np.max(self.vertices,axis=0)))

    def apply_scale(self,scale):
        self.vertices=self.vertices*np.asarray(scale,float)


def _stl(path):
    data=path.read_bytes()
    if len(data)>=84:
        count=struct.unpack_from('<I',data,80)[0]
        if 84+count*50==len(data):
            triangles=np.empty((count,3,3),np.float32)
            for index in range(count):
                values=struct.unpack_from('<12f',data,84+index*50)
                triangles[index]=np.asarray(values[3:],np.float32).reshape(3,3)
            return triangles.reshape(-1,3).astype(float)
    vertices=[]
    for line in data.decode('utf-8',errors='ignore').splitlines():
        fields=line.strip().split()
        if len(fields)==4 and fields[0].lower()=='vertex':vertices.append([float(x) for x in fields[1:]])
    return np.asarray(vertices,float).reshape(-1,3)


def _dae(path):
    root=ET.parse(str(path)).getroot();namespace=root.tag.split('}')[0]+'}' if '}' in root.tag else ''
    sources={element.get('id'):element for element in root.findall('.//'+namespace+'source')}
    position_ids=[]
    for vertices in root.findall('.//'+namespace+'vertices'):
        for item in vertices.findall(namespace+'input'):
            if item.get('semantic')=='POSITION':position_ids.append(item.get('source','').lstrip('#'))
    output=[]
    for source_id in position_ids:
        source=sources.get(source_id)
        if source is None:continue
        values_node=source.find(namespace+'float_array')
        accessor=source.find('.//'+namespace+'accessor')
        if values_node is None:continue
        values=np.fromstring(values_node.text or '',sep=' ',dtype=float)
        stride=int(accessor.get('stride','3')) if accessor is not None else 3
        if stride>=3 and len(values)>=stride:output.append(values.reshape(-1,stride)[:,:3])
    if not output:raise ValueError('Collada mesh has no POSITION source: '+str(path))
    scale=1.0
    unit=root.find('.//'+namespace+'asset/'+namespace+'unit')
    if unit is not None:scale=float(unit.get('meter','1'))
    return np.concatenate(output)*scale


def load_mesh(path):
    path=Path(path)
    suffix=path.suffix.lower()
    if suffix=='.stl':vertices=_stl(path)
    elif suffix=='.dae':vertices=_dae(path)
    else:raise ValueError('Unsupported mesh format: '+str(path))
    mesh=VertexMesh(np.asarray(vertices,float))
    if mesh.is_empty or not np.all(np.isfinite(mesh.vertices)):raise ValueError('Empty or invalid mesh: '+str(path))
    return mesh
