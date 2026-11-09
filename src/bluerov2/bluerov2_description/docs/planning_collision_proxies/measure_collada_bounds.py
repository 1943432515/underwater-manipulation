"""Report raw Collada POSITION bounds and declared unit; no transform assumptions."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def inspect(path):
    root = ET.parse(path).getroot()
    ns = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
    unit = root.find('c:asset/c:unit', ns)
    position_arrays = []
    for source in root.findall('.//c:library_geometries/c:geometry/c:mesh/c:source', ns):
        if 'position' not in source.attrib.get('id', '').lower():
            continue
        arr = source.find('c:float_array', ns)
        if arr is not None:
            position_arrays.append(np.fromstring(arr.text, sep=' ').reshape(-1, 3))
    if not position_arrays:
        raise ValueError(f'No POSITION arrays found: {path}')
    vertices = np.concatenate(position_arrays)
    matrices = root.findall('.//c:visual_scene//c:matrix', ns)
    matrix_count = len(matrices)
    if matrix_count > 1:
        raise ValueError(f'Multiple visual-scene matrices require geometry-instance matching: {path}')
    matrix = (np.fromstring(matrices[0].text, sep=' ').reshape(4, 4).T
              if matrices else np.eye(4))
    vertex_homogeneous = np.c_[vertices, np.ones(len(vertices))]
    # Xacro specifies 0.01 for Ping360 and leaves propeller meshes at scale 1.
    xacro_scale = 0.01 if path.name == 'ping360_sonar.dae' else 1.0
    effective = (vertex_homogeneous @ matrix.T)[:, :3]
    effective *= float(unit.attrib.get('meter', 1)) if unit is not None else 1
    effective *= xacro_scale
    result = {
        'file': str(path), 'vertices': len(vertices),
        'declared_meter_per_unit': float(unit.attrib.get('meter', 1)) if unit is not None else 1,
        'raw_min': vertices.min(axis=0).tolist(),
        'raw_max': vertices.max(axis=0).tolist(),
        'raw_span': np.ptp(vertices, axis=0).tolist(),
        'visual_scene_matrices': matrix_count,
        'xacro_scale': xacro_scale,
        'effective_min_m': effective.min(axis=0).tolist(),
        'effective_max_m': effective.max(axis=0).tolist(),
        'effective_span_m': np.ptp(effective, axis=0).tolist(),
        'max_radial_yz_m': float(np.linalg.norm(effective[:, 1:3], axis=1).max()),
        'max_radial_xy_m': float(np.linalg.norm(effective[:, :2], axis=1).max()),
        'warning': 'Assumes COLLADA unit, one visual-scene matrix and Xacro mesh scale; verify renderer agreement before physical claims',
    }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mesh', nargs='+', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rows = [inspect(path) for path in args.mesh]
    args.output.write_text(json.dumps(rows, indent=2) + '\n')
    for row in rows:
        print(Path(row['file']).name, 'effective_min=', row['effective_min_m'],
              'effective_max=', row['effective_max_m'],
              'unit=', row['declared_meter_per_unit'], 'matrices=', row['visual_scene_matrices'])


if __name__ == '__main__':
    main()
