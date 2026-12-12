#!/usr/bin/env python3
"""Actual DUFOMap engine test on synthetic world-frame scans, not radar accuracy."""
import importlib.util
from pathlib import Path
import sys
import tempfile

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/scanner_backend'))
from scanner_backend.dufomap_export import write_frame
from scanner_backend.pcd import read_pcd
from scanner_backend.storage import atomic_json

spec = importlib.util.spec_from_file_location('scanner_dufo_runner', Path(__file__).with_name('run_dufomap.py'))
runner = importlib.util.module_from_spec(spec); spec.loader.exec_module(runner)


def verify(root):
    root = Path(root); data = root/'input'; (data/'pcd').mkdir(parents=True)
    # Shift away from the world origin to catch accidental double transformation.
    origin = np.array([10., 20., 30.], dtype=np.float32)
    a = np.linspace(-1.2, 1.2, 61, dtype=np.float32)
    y, z = np.meshgrid(a, a)
    wall = np.column_stack([np.full(y.size, 3.), y.ravel(), z.ravel()]).astype('<f4')
    b = np.linspace(-.2, .2, 21, dtype=np.float32); y, z = np.meshgrid(b, b)
    person = np.column_stack([np.ones(y.size), y.ravel(), z.ravel()]).astype('<f4')
    visible_wall = wall[(np.abs(wall[:, 1]) > .65) | (np.abs(wall[:, 2]) > .65)]
    frames = [np.concatenate([visible_wall, person]), wall, wall]
    for index, xyz in enumerate(frames):
        values = np.column_stack([xyz + origin, np.full(len(xyz), 77)]).astype('<f4')
        write_frame(data/'pcd'/f'{index:06d}.pcd', values.tobytes(), [*origin.tolist(), 1, 0, 0, 0])
    atomic_json(data/'export.json', {'format': 'dufomap-world-pcd-v1', 'state': 'completed', 'frames': len(frames)})
    report = runner.run(data, root/'output', threads=4)
    assert report['dynamic_points'] > 0, report
    assert report['static_points'] > len(wall), report
    assert report['raw_points'] == sum(map(len, frames)), report
    assert report['static_points'] + report['dynamic_points'] == report['raw_points']
    for name, key in [('raw_map.pcd', 'raw_points'), ('static_map.pcd', 'static_points'), ('dynamic_points.pcd', 'dynamic_points')]:
        binary, count = read_pcd(root/'output'/name, maximum=100000)
        assert count == report[key]
        points = np.frombuffer(binary, dtype='<f4').reshape(-1, 4)
        assert np.all(points[:, 3] == 77), 'intensity changed'
        assert np.all(points[:, 0] >= origin[0]), 'world coordinates changed'
        if name == 'dynamic_points.pcd':
            np.testing.assert_allclose(points[:, 0], origin[0] + 1, atol=1e-5)
            assert np.all(np.abs(points[:, 1:] - [20, 30, 77]) <= [.201, .201, 0]), 'static wall was removed'
    try:
        runner.run(data, root/'output', threads=1)
    except FileExistsError:
        pass
    else:
        raise AssertionError('existing output was overwritten')
    print('DUFOMap synthetic engine passed: correct world origin, dynamic removal, static retention, XYZI and output protection')


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as root: verify(root)
