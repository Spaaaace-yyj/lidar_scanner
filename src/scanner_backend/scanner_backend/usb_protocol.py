"""LSAO/1 framed stream shared with the Android accessory client.

All integers are little-endian. A bounded decoder handles arbitrary USB read
boundaries. Session IDs prevent requests buffered by an old USB session running
again after reconnect. Point clouds never pass through JSON or base64 in mobile mode.
"""
from collections import OrderedDict, deque
import json
import struct
import threading
import zlib

MAGIC = b'LSAO'
VERSION = 1
JSON = 1
CLOUD_BEGIN = 2
CLOUD_CHUNK = 3
CLOUD_END = 4
HEADER = struct.Struct('<4sBBHIII')
MAX_JSON = 2 * 1024 * 1024
MAX_POINTS = 120000
CHUNK_SIZE = 32768
LIMITS = {JSON: MAX_JSON, CLOUD_BEGIN: 4096, CLOUD_CHUNK: CHUNK_SIZE + 4, CLOUD_END: 4}


def encode(kind, session, sequence, payload):
    if kind not in LIMITS or len(payload) > LIMITS[kind]:
        raise ValueError('USB 帧类型或长度无效')
    return HEADER.pack(MAGIC, VERSION, kind, 0, session, sequence, len(payload)) + payload


def json_frame(value, session):
    payload = json.dumps(value, ensure_ascii=False, separators=(',', ':'), allow_nan=False).encode()
    # A short packet terminates accessory reads even at USB packet boundaries.
    if (HEADER.size + len(payload)) % 512 == 0:
        payload += b' '
    return encode(JSON, session, 0, payload)


class Decoder:
    def __init__(self):
        self.buffer = bytearray()
        self.discarded = 0

    def feed(self, data):
        if len(data) > MAX_JSON + HEADER.size:
            raise ValueError('USB 输入块超出上限')
        self.buffer.extend(data)
        result = []
        while len(self.buffer) >= HEADER.size:
            if self.buffer[:4] != MAGIC:
                position = self.buffer.find(MAGIC, 1)
                count = position if position >= 0 else len(self.buffer) - 3
                self.discarded += count
                del self.buffer[:count]
                continue
            _, version, kind, flags, session, sequence, size = HEADER.unpack_from(self.buffer)
            if version != VERSION or flags or kind not in LIMITS or size > LIMITS.get(kind, 0):
                self.discarded += 1
                del self.buffer[0]
                continue
            if len(self.buffer) < HEADER.size + size:
                break
            payload = bytes(self.buffer[HEADER.size:HEADER.size + size])
            del self.buffer[:HEADER.size + size]
            result.append((kind, session, sequence, payload))
        return result


def cloud_frames(binary, frame_id, session, sequence, maximum=80000):
    if len(binary) % 16:
        raise ValueError('XYZI 长度无效')
    count = len(binary) // 16
    step = max(1, (count + maximum - 1) // maximum)
    if step > 1:
        # NumPy is already a scanner dependency; slicing makes one bounded copy.
        import numpy as np
        binary = np.frombuffer(binary, dtype='V16')[::step].tobytes()
    count = len(binary) // 16
    if count > MAX_POINTS:
        raise ValueError('手机预览点数超出上限')
    metadata = json.dumps({'count': count, 'stride': 16, 'frame_id': frame_id,
                           'format': 'xyzi-f32le'}, separators=(',', ':')).encode()
    yield encode(CLOUD_BEGIN, session, sequence, metadata)
    for offset in range(0, len(binary), CHUNK_SIZE):
        yield encode(CLOUD_CHUNK, session, sequence,
                     struct.pack('<I', offset) + binary[offset:offset + CHUNK_SIZE])
    yield encode(CLOUD_END, session, sequence, struct.pack('<I', zlib.crc32(binary)))


class Outbox:
    """Priority control + one latest pending cloud, independent of USB throughput."""
    def __init__(self):
        self.lock = threading.Lock()
        self.controls = deque(maxlen=64)
        self.telemetry = OrderedDict()
        self.telemetry_replaced = 0
        self.cloud = None
        self.dropped = 0

    def control(self, value, session=None):
        with self.lock:
            event = value.get('event') if isinstance(value, dict) else None
            if event in {'pose', 'status', 'replay'}:
                if event in self.telemetry: self.telemetry_replaced += 1
                self.telemetry[event] = (session, value)
                return
            if len(self.controls) == self.controls.maxlen:
                raise OverflowError('手机控制消息积压，请重新连接')
            self.controls.append((session, value))

    def preview(self, binary, frame_id):
        with self.lock:
            if self.cloud is not None: self.dropped += 1
            self.cloud = (binary, frame_id)

    def clear(self):
        with self.lock:
            self.controls.clear()
            self.telemetry.clear()
            self.cloud = None

    def reset_preview(self):
        with self.lock:
            self.cloud = None
            self.telemetry.clear()

    def take_envelope(self):
        with self.lock:
            if self.controls: return self.controls.popleft()
            return self.telemetry.popitem(last=False)[1] if self.telemetry else None

    def take_control(self):
        envelope = self.take_envelope()
        return envelope[1] if envelope is not None else None

    def take_cloud(self):
        with self.lock:
            value, self.cloud = self.cloud, None
            return value
