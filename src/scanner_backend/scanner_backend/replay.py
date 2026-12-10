"""Deterministic indexed playback, independent of ROS discovery and wall-clock time."""
from __future__ import annotations

import bisect
import json
import math
from pathlib import Path
import threading
import time


def read_index(path, binary_size=None):
    result = []
    previous = -1
    with Path(path).open(encoding='utf-8') as stream:
        for line in stream:
            try:
                row = json.loads(line)
                stamp = int(row['t_ns'])
                if stamp < previous or stamp < 0:
                    continue
                if binary_size is not None:
                    offset, count = int(row['offset']), int(row['count'])
                    if min(offset, count) < 0 or offset + count * 16 > binary_size:
                        continue
                else:
                    pose = row['pose']
                    if len(pose) != 7 or not all(math.isfinite(v) for v in pose):
                        continue
                result.append(row)
                previous = stamp
            except (ValueError, KeyError, TypeError):
                # A crash can leave the final JSON line incomplete.
                continue
    return result


class ReplayPlayer:
    def __init__(self, project_path, on_frame, on_pose, on_reset, on_state, on_error):
        self.path = Path(project_path)
        self.frames = read_index(self.path / 'capture/frames.jsonl',
                                 (self.path / 'capture/clouds.bin').stat().st_size)
        self.poses = read_index(self.path / 'capture/poses.jsonl')
        if not self.frames:
            raise ValueError('项目没有可回放的点云帧；仍可打开已保存的 PCD')
        self.frame_times = [row['t_ns'] for row in self.frames]
        self.pose_times = [row['t_ns'] for row in self.poses]
        self.duration = max(self.frame_times[-1], self.pose_times[-1] if self.pose_times else 0) / 1e9
        self.on_frame, self.on_pose, self.on_reset = on_frame, on_pose, on_reset
        self.on_state, self.on_error = on_state, on_error
        self.condition = threading.Condition()
        self.closed = False
        self.playing = False
        self.speed = 1.0
        self.position = 0.0
        self.seek_target = 0.0
        self.generation = 0
        self.thread = threading.Thread(target=self._run, name='project-replay', daemon=True)
        self.thread.start()

    def state(self, rebuilding=False):
        return {'position': self.position, 'duration': self.duration, 'speed': self.speed,
                'playing': self.playing, 'rebuilding': rebuilding}

    def play(self):
        with self.condition:
            if self.position >= self.duration:
                self.seek_target = 0.0
                self.generation += 1
            self.playing = True
            self.condition.notify_all()

    def pause(self):
        with self.condition:
            self.playing = False
            self.condition.notify_all()
        self.on_state(self.state())

    def seek(self, position):
        with self.condition:
            self.seek_target = min(max(float(position), 0.0), self.duration)
            self.generation += 1
            self.condition.notify_all()

    def set_speed(self, speed):
        speed = float(speed)
        if speed not in [0.25, 0.5, 1.0, 2.0, 4.0]:
            raise ValueError('回放速度仅支持 0.25 / 0.5 / 1 / 2 / 4 倍')
        with self.condition:
            self.speed = speed
            self.condition.notify_all()

    def close(self):
        with self.condition:
            self.closed = True
            self.generation += 1
            self.condition.notify_all()
        if threading.current_thread() != self.thread:
            self.thread.join(timeout=5)

    def _pose(self, position):
        index = bisect.bisect_right(self.pose_times, int(position * 1e9)) - 1
        if index >= 0:
            self.on_pose(self.poses[index]['pose'])

    def _run(self):
        try:
            with (self.path / 'capture/clouds.bin').open('rb') as stream:
                index = 0
                previous_wall = time.monotonic()
                previous_emit = 0.0
                while True:
                    with self.condition:
                        if self.closed:
                            return
                        target = self.seek_target
                        self.seek_target = None
                        generation = self.generation
                        playing = self.playing
                    if target is not None:
                        self.on_state(self.state(True))
                        self.on_reset()
                        end = bisect.bisect_right(self.frame_times, int(target * 1e9))
                        for current in range(end):
                            with self.condition:
                                if self.closed:
                                    return
                                if self.generation != generation:
                                    break
                            row = self.frames[current]
                            stream.seek(row['offset'])
                            data = stream.read(row['count'] * 16)
                            if len(data) != row['count'] * 16:
                                raise ValueError('回放点云数据不完整')
                            self.on_frame(data)
                        with self.condition:
                            if self.generation != generation:
                                continue
                            self.position = target
                        index = end
                        self._pose(target)
                        self.on_state(self.state())
                        previous_wall = time.monotonic()
                    now = time.monotonic()
                    with self.condition:
                        if self.playing:
                            self.position = min(self.duration, self.position +
                                                (now - previous_wall) * self.speed)
                        position = self.position
                    previous_wall = now
                    if playing:
                        while index < len(self.frames) and self.frame_times[index] <= int(position * 1e9):
                            row = self.frames[index]
                            stream.seek(row['offset'])
                            data = stream.read(row['count'] * 16)
                            if len(data) != row['count'] * 16:
                                raise ValueError('回放点云数据不完整')
                            self.on_frame(data)
                            index += 1
                        self._pose(position)
                        if position >= self.duration:
                            with self.condition:
                                self.playing = False
                    if now - previous_emit >= 0.1:
                        self.on_state(self.state())
                        previous_emit = now
                    with self.condition:
                        self.condition.wait(timeout=0.02 if self.playing else 0.2)
        except Exception as error:
            self.on_error('项目回放失败：' + str(error))
