#!/usr/bin/env python3
"""Reproducible bounded open-area preview benchmark; not a phone FPS test."""
import argparse
import json
import time

import numpy as np
from scanner_backend.pcd import VoxelPreview


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--frames', type=int, default=200)
    args = parser.parse_args()
    preview = VoxelPreview()
    random = np.random.default_rng(7)
    additions, snapshots = [], []
    for _ in range(args.frames):
        values = random.random((20000, 4), dtype=np.float32)
        binary = (values * [200, 200, 10, 255]).astype('<f4').tobytes()
        started = time.perf_counter(); preview.add(binary)
        additions.append((time.perf_counter() - started) * 1000)
        started = time.perf_counter(); snapshot = preview.snapshot()
        snapshots.append((time.perf_counter() - started) * 1000)
    print(json.dumps({'frames': args.frames, 'input_points_per_frame': 20000,
                      'cache_points': len(preview.points), 'preview_points': len(snapshot) // 16,
                      'add_ms_p50_p95': np.percentile(additions, [50, 95]).tolist(),
                      'snapshot_ms_p50_p95': np.percentile(snapshots, [50, 95]).tolist()}, indent=2))


if __name__ == '__main__': main()
