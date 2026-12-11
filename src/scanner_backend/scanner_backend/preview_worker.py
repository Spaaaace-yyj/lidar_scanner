"""Lossy live preview worker; archival writes never pass through this queue."""
import threading
import time


class PreviewWorker:
    def __init__(self):
        self.condition = threading.Condition()
        self.pending = self.latest = None
        self.closed = False
        self.dropped = self.completed = 0
        self.processing_ms = 0.0
        self.error = ''
        self.thread = threading.Thread(target=self._run, name='live-preview', daemon=True)
        self.thread.start()

    def submit(self, preview, binary):
        with self.condition:
            if self.closed: return
            if self.pending is not None: self.dropped += 1
            self.pending = (preview, preview.generation, binary)
            self.condition.notify()

    def snapshot(self, preview):
        with self.condition:
            if self.latest and self.latest[:2] == (preview, preview.generation):
                return self.latest[2]
            return b''

    def status(self):
        with self.condition:
            return {'pending': self.pending is not None, 'dropped_frames': self.dropped,
                    'completed_frames': self.completed, 'processing_ms': self.processing_ms,
                    'age_ms': (time.monotonic() - self.latest[3]) * 1000 if self.latest else None,
                    'error': self.error}

    def _run(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.closed or self.pending is not None)
                if self.closed: return
                preview, generation, binary = self.pending
                self.pending = None
            started = time.monotonic()
            try:
                preview.add(binary, generation)
                snapshot = preview.snapshot()
                with self.condition:
                    if generation == preview.generation and not self.closed:
                        self.latest = (preview, generation, snapshot, time.monotonic())
                        self.processing_ms = (time.monotonic() - started) * 1000
                        self.completed += 1
                        self.error = ''
            except Exception as error:
                with self.condition: self.error = str(error)

    def close(self):
        with self.condition:
            self.closed = True
            self.pending = self.latest = None
            self.condition.notify()
        self.thread.join(timeout=3)
