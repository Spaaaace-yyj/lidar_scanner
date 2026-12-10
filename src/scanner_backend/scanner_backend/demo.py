"""Explicit synthetic commissioning mode; it never claims to produce a real ROS bag."""
import math
import threading
import time

import numpy as np


class DemoBridge:
    def __init__(self, manager):
        self.manager = manager
        self.driver_running = False
        self.mapping_enabled = False
        self.closed = threading.Event()
        self.started = time.monotonic()
        random = np.random.default_rng(17)
        wall = []
        for axis, limit in [(0, -6), (0, 6), (1, -5), (1, 5)]:
            cloud = np.zeros((2400, 4), dtype='<f4')
            cloud[:, axis] = limit
            cloud[:, 1 - axis] = random.uniform(-5 if axis == 0 else -6, 5 if axis == 0 else 6, len(cloud))
            cloud[:, 2] = random.uniform(0, 3.2, len(cloud))
            cloud[:, 3] = random.uniform(10, 180, len(cloud))
            wall.append(cloud)
        floor = np.zeros((5000, 4), dtype='<f4')
        floor[:, 0], floor[:, 1] = random.uniform(-6, 6, len(floor)), random.uniform(-5, 5, len(floor))
        floor[:, 3] = 50
        self.points = np.concatenate(wall + [floor])
        self.thread = threading.Thread(target=self._run, name='synthetic-sensor', daemon=True)
        self.thread.start()

    def _run(self):
        count = 0
        while not self.closed.wait(0.02):
            if not self.driver_running:
                continue
            self.manager.sensor('imu')
            count += 1
            if count % 5:
                continue
            self.manager.sensor('lidar')
            if not self.mapping_enabled:
                continue
            elapsed = time.monotonic() - self.started
            angle = elapsed * 0.18
            pose = [3 * math.cos(angle), 2.5 * math.sin(angle), 0.8,
                    0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2)]
            stamp = time.time_ns()
            self.manager.odometry(pose, stamp, self.manager.config['map_frame'])
            start = (count * 71) % len(self.points)
            indices = (np.arange(3000) + start) % len(self.points)
            self.manager.cloud(self.points[indices].tobytes(), stamp, self.manager.config['map_frame'])

    def close(self):
        self.closed.set()
        self.thread.join(timeout=2)
