"""Own process groups only. Never stop unrelated ROS nodes by name."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time


class ManagedProcess:
    def __init__(self, name, argv, logfile, on_log=None, environment=None, cwd=None):
        self.name, self.argv, self.logfile = name, list(argv), Path(logfile)
        self.on_log = on_log or (lambda *args: None)
        self.environment, self.cwd = environment, cwd
        self.process = None
        self.thread = None
        self.forced = False
        self.requested_stop = False

    def start(self):
        self.logfile.parent.mkdir(parents=True, exist_ok=True)
        # Resolve failure before creating a partially managed child.
        log = self.logfile.open('a', encoding='utf-8')
        try:
            self.process = subprocess.Popen(
                [sys.executable, '-m', 'scanner_backend.child', '--parent-pid', str(os.getpid()), '--'] + self.argv,
                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, text=True, encoding='utf-8', errors='replace',
                env=self.environment, cwd=self.cwd, start_new_session=True, bufsize=1,
            )
        except Exception:
            log.close()
            raise

        def consume():
            try:
                for line in self.process.stdout:
                    log.write(line)
                    log.flush()
                    self.on_log(self.name, line.rstrip()[-2000:])
            finally:
                log.close()
                self.process.stdout.close()
        self.thread = threading.Thread(target=consume, daemon=True, name=self.name + '-log')
        self.thread.start()
        return self

    def alive(self):
        return self.process is not None and self.process.poll() is None

    @property
    def exit_code(self):
        return self.process.poll() if self.process else None

    def stop(self, interrupt_timeout=20.0, terminate_timeout=3.0):
        self.requested_stop = True
        if self.process is None:
            return
        for sig, timeout in [(signal.SIGINT, interrupt_timeout),
                             (signal.SIGTERM, terminate_timeout), (signal.SIGKILL, 2.0)]:
            if not self.alive():
                break
            if sig != signal.SIGINT:
                self.forced = True
            try:
                os.killpg(self.process.pid, sig)
            except ProcessLookupError:
                break
            try:
                self.process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                continue
        if self.thread:
            self.thread.join(timeout=1)
        if self.alive():
            raise RuntimeError(self.name + ' 进程组未能退出')
