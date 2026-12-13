"""PCD preview reader (ASCII, binary and PCL binary_compressed) and bounded previews."""
from __future__ import annotations

from collections import OrderedDict
import math
from pathlib import Path
import struct
import threading

import numpy as np


def lzf_decompress(data, expected):
    out = bytearray()
    index = 0
    while index < len(data):
        control = data[index]
        index += 1
        if control < 32:
            count = control + 1
            if index + count > len(data):
                raise ValueError('LZF 字面量数据不完整')
            out.extend(data[index:index + count])
            index += count
        else:
            count = control >> 5
            offset = (control & 31) << 8
            if count == 7:
                if index >= len(data):
                    raise ValueError('LZF 长度数据不完整')
                count += data[index]
                index += 1
            if index >= len(data):
                raise ValueError('LZF 偏移数据不完整')
            offset += data[index] + 1
            index += 1
            count += 2
            start = len(out) - offset
            if start < 0 or len(out) + count > expected:
                raise ValueError('LZF 引用越界')
            for position in range(start, start + count):
                out.append(out[position])
        if len(out) > expected:
            raise ValueError('LZF 解压长度超过声明值')
    if len(out) != expected:
        raise ValueError('LZF 解压长度不匹配')
    return bytes(out)


def _header(stream):
    header = {}
    total = 0
    while total < 65536:
        raw = stream.readline(8192)
        total += len(raw)
        if not raw:
            break
        line = raw.decode('ascii').strip()
        if not line or line.startswith('#'):
            continue
        key, *values = line.split()
        header[key.upper()] = values
        if key.upper() == 'DATA':
            break
    if 'DATA' not in header or 'FIELDS' not in header:
        raise ValueError('PCD 文件头无效')
    fields = header['FIELDS']
    sizes = list(map(int, header['SIZE']))
    types = header['TYPE']
    counts = list(map(int, header.get('COUNT', ['1'] * len(fields))))
    if not (len(fields) == len(sizes) == len(types) == len(counts)):
        raise ValueError('PCD 字段定义长度不一致')
    if len(set(fields)) != len(fields) or any(c < 1 or c > 1024 for c in counts):
        raise ValueError('PCD 字段或 COUNT 无效')
    points = int(header['POINTS'][0]) if 'POINTS' in header else int(header['WIDTH'][0]) * int(header.get('HEIGHT', ['1'])[0])
    if points < 0:
        raise ValueError('PCD 点数无效')
    dtype_fields = []
    type_map = {('F', 4): '<f4', ('F', 8): '<f8',
                ('I', 1): 'i1', ('I', 2): '<i2', ('I', 4): '<i4', ('I', 8): '<i8',
                ('U', 1): 'u1', ('U', 2): '<u2', ('U', 4): '<u4', ('U', 8): '<u8'}
    for name, size, kind, count in zip(fields, sizes, types, counts):
        if (kind, size) not in type_map:
            raise ValueError('不支持的 PCD 字段类型')
        spec = type_map[(kind, size)]
        dtype_fields.append((name, spec) if count == 1 else (name, spec, (count,)))
    if not {'x', 'y', 'z'} <= set(fields):
        raise ValueError('PCD 缺少 x/y/z 字段')
    for name in ['x', 'y', 'z']:
        if counts[fields.index(name)] != 1:
            raise ValueError('PCD 坐标字段的 COUNT 必须为 1')
    for name in ['intensity', 'reflectivity']:
        if name in fields and counts[fields.index(name)] != 1:
            raise ValueError('PCD 强度字段的 COUNT 必须为 1')
    return header, fields, sizes, counts, points, np.dtype(dtype_fields)


def read_pcd(path, maximum=120000, decompression_limit=512 * 1024 * 1024):
    if maximum < 1:
        raise ValueError('预览点数必须大于零')
    path = Path(path)
    with path.open('rb') as stream:
        header, fields, sizes, counts, points, dtype = _header(stream)
        offset = stream.tell()
        stride = max(1, math.ceil(points / maximum))
        mode = header['DATA'][0].lower()
        if points == 0:
            return b'', 0
        if mode == 'binary':
            if path.stat().st_size - offset < points * dtype.itemsize:
                raise ValueError('PCD 二进制数据不完整')
            array = np.memmap(path, dtype=dtype, mode='r', offset=offset, shape=(points,))[::stride]
        elif mode == 'ascii':
            selected = []
            valid = 0
            columns = sum(counts)
            for raw in stream:
                if not raw.strip():
                    continue
                values = raw.split()
                if len(values) != columns:
                    raise ValueError('PCD ASCII 数据列数不匹配')
                if valid % stride == 0:
                    selected.append([float(value) for value in values])
                valid += 1
            if valid != points:
                raise ValueError('PCD ASCII 点数与文件头不匹配')
            matrix = np.asarray(selected)
            column_offsets = np.cumsum([0] + counts[:-1]).tolist()
            channels = [matrix[:, column_offsets[fields.index(name)]] for name in ['x', 'y', 'z']]
            intensity = next((name for name in ['intensity', 'reflectivity'] if name in fields), None)
            channels.append(matrix[:, column_offsets[fields.index(intensity)]] if intensity else np.zeros(len(matrix)))
            return _canonical(channels), points
        elif mode == 'binary_compressed':
            lengths = stream.read(8)
            if len(lengths) != 8:
                raise ValueError('PCD 压缩长度不完整')
            compressed, expanded = struct.unpack('<II', lengths)
            if expanded != points * dtype.itemsize or max(compressed, expanded) > decompression_limit:
                raise ValueError('压缩 PCD 超出解压预览上限或长度无效；请转为 binary PCD 后查看')
            payload = stream.read(compressed)
            if len(payload) != compressed:
                raise ValueError('PCD 压缩数据不完整')
            unpacked = lzf_decompress(payload, expanded)
            channels = {}
            position = 0
            # PCL binary_compressed stores one field for all points, then the next field.
            for name, size, count in zip(fields, sizes, counts):
                field_dtype = dtype.fields[name][0]
                if count == 1:
                    channels[name] = np.frombuffer(unpacked, dtype=field_dtype, count=points, offset=position)[::stride]
                position += points * size * count
            intensity = channels.get('intensity', channels.get('reflectivity', np.zeros(len(channels['x']))))
            return _canonical([channels['x'], channels['y'], channels['z'], intensity]), points
        else:
            raise ValueError('不支持的 PCD DATA 格式：' + mode)
        intensity = next((name for name in ['intensity', 'reflectivity'] if name in fields), None)
        values = [array[name] for name in ['x', 'y', 'z']]
        values.append(array[intensity] if intensity else np.zeros(len(array)))
        return _canonical(values), points


def _canonical(channels):
    result = np.column_stack(channels).astype('<f4')
    result = result[np.isfinite(result).all(axis=1)]
    return result.tobytes()


def iter_pcd_xyzi(path, chunk_size=131072, decompression_limit=512 * 1024 * 1024):
    """Read ALL points in bounded XYZI blocks; never use the preview stride.

    Binary PCD is memory mapped. PCL compressed files use the same guarded LZF
    decoder as the viewer; large compressed files must first become binary PCD.
    Non-finite rows are deliberately left for the consumer to count/filter.
    """
    if chunk_size < 1:
        raise ValueError('PCD 分块点数必须大于零')
    path = Path(path)
    with path.open('rb') as stream:
        header, fields, sizes, counts, points, dtype = _header(stream)
        mode = header['DATA'][0].lower()
        intensity = next((name for name in ['intensity', 'reflectivity'] if name in fields), None)
        names = ['x', 'y', 'z'] + ([intensity] if intensity else [])
        if mode == 'binary':
            offset = stream.tell()
            if path.stat().st_size - offset != points * dtype.itemsize:
                raise ValueError('PCD 二进制数据长度与文件头不匹配')
            if not points:
                return
            array = np.memmap(path, dtype=dtype, mode='r', offset=offset, shape=(points,))
            for start in range(0, points, chunk_size):
                block = array[start:start + chunk_size]
                channels = [block[name] for name in names]
                if not intensity:
                    channels.append(np.zeros(len(block)))
                yield np.column_stack(channels).astype(np.float64)
        elif mode == 'ascii':
            columns = sum(counts)
            offsets = np.cumsum([0] + counts[:-1]).tolist()
            indices = [offsets[fields.index(name)] for name in names]
            selected, read = [], 0
            for raw in stream:
                if not raw.strip():
                    continue
                values = raw.split()
                if len(values) != columns:
                    raise ValueError('PCD ASCII 数据列数不匹配')
                row = [float(value) for value in values]
                selected.append([row[index] for index in indices] + ([] if intensity else [0.]))
                read += 1
                if len(selected) == chunk_size:
                    yield np.asarray(selected, dtype=np.float64)
                    selected = []
            if read != points:
                raise ValueError('PCD ASCII 点数与文件头不匹配')
            if selected:
                yield np.asarray(selected, dtype=np.float64)
        elif mode == 'binary_compressed':
            lengths = stream.read(8)
            if len(lengths) != 8:
                raise ValueError('PCD 压缩长度不完整')
            compressed, expanded = struct.unpack('<II', lengths)
            if expanded != points * dtype.itemsize or max(compressed, expanded) > decompression_limit:
                raise ValueError('压缩 PCD 超出 512 MiB 解压上限，请先转换为 binary PCD；导出不会抽稀输入')
            payload = stream.read(compressed)
            if len(payload) != compressed or stream.read(1):
                raise ValueError('PCD 压缩数据长度不匹配')
            unpacked = lzf_decompress(payload, expanded)
            channels, position = {}, 0
            for name, size, count in zip(fields, sizes, counts):
                if name in names:
                    channels[name] = np.frombuffer(unpacked, dtype=dtype.fields[name][0], count=points, offset=position)
                position += points * size * count
            for start in range(0, points, chunk_size):
                values = [channels[name][start:start + chunk_size] for name in names]
                if not intensity:
                    values.append(np.zeros(min(chunk_size, points - start)))
                yield np.column_stack(values).astype(np.float64)
        else:
            raise ValueError('不支持的 PCD DATA 格式：' + mode)


class VoxelPreview:
    def __init__(self, voxel=0.12, maximum=120000, cache=350000):
        self.voxel, self.maximum, self.cache = voxel, maximum, cache
        self.points = OrderedDict()
        self.values = np.empty((cache, 4), dtype='<f4')
        self.generation = 0
        self.lock = threading.Lock()

    def clear(self):
        with self.lock:
            self.generation += 1
            self.points.clear()

    def add(self, binary, generation=None):
        generation = self.generation if generation is None else generation
        if not binary:
            return
        values = np.frombuffer(binary, dtype='<f4').reshape((-1, 4))
        values = values[np.isfinite(values).all(axis=1)]
        if not len(values):
            return
        keys = np.floor(values[:, :3] / self.voxel).astype(np.int64)
        packed = keys.view('V24').reshape(-1)
        _, indices = np.unique(packed, return_index=True)
        with self.lock:
            if generation != self.generation: return
            updates = {}
            for key, index in zip(packed[indices].tolist(), indices):
                slot = self.points.get(key)
                if slot is None:
                    slot = len(self.points) if len(self.points) < self.cache else self.points.popitem(last=False)[1]
                    self.points[key] = slot
                updates[slot] = index
            # A batch may evict/reuse the same slot. Write only its final value.
            slots = np.fromiter(updates, dtype=np.intp)
            sources = np.fromiter(updates.values(), dtype=np.intp)
            self.values[slots] = values[sources]

    def snapshot(self):
        with self.lock:
            step = max(1, math.ceil(len(self.points) / self.maximum))
            # Dense slots stay valid after FIFO eviction. No Python tuple walk
            # or whole-map float conversion on the application's event loop.
            return self.values[:len(self.points):step].tobytes()
