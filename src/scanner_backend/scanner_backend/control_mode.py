"""One live control mode per user, even with different project roots/sockets."""
import fcntl
import json
import os
from pathlib import Path


class ModeLease:
    def __init__(self, path, mode):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.stream = self.path.open('a+')
        try:
            fcntl.flock(self.stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self.stream.seek(0)
            detail = self.stream.read(1024)
            self.stream.close()
            raise RuntimeError('扫描服务已被另一模式占用，请先停止它再切换。' + detail)
        self.stream.seek(0); self.stream.truncate()
        json.dump({'control_mode': mode, 'pid': os.getpid()}, self.stream)
        self.stream.flush()

    def close(self):
        self.stream.close()
