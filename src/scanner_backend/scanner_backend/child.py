"""Linux child supervisor: stop owned ROS process groups if the backend dies."""
import ctypes
import os
import signal
import subprocess
import sys
import time


def main():
    command = sys.argv[1:]
    if command and command[0] == '--':
        command = command[1:]
    if not command:
        return 2
    parent = os.getppid()
    death = [False]

    def parent_gone(_signal, _frame):
        death[0] = True
        # Normal group interrupts already reach every child. This path is only
        # used by the kernel's parent-death notification.
        os.killpg(os.getpgrp(), signal.SIGINT)

    signal.signal(signal.SIGINT, lambda *_: None)
    signal.signal(signal.SIGTERM, lambda *_: None)
    signal.signal(signal.SIGUSR1, parent_gone)
    if ctypes.CDLL(None, use_errno=True).prctl(1, signal.SIGUSR1, 0, 0, 0) != 0:
        raise OSError(ctypes.get_errno(), 'Cannot register Linux parent-death signal')
    if os.getppid() != parent:
        return 1
    child = subprocess.Popen(command)
    deadline = None
    stage = 0
    while child.poll() is None:
        if death[0]:
            if deadline is None:
                deadline = time.monotonic() + 20
            elif time.monotonic() > deadline:
                os.killpg(os.getpgrp(), signal.SIGTERM if stage == 0 else signal.SIGKILL)
                stage += 1
                deadline = time.monotonic() + 3
        time.sleep(0.05)
    return child.returncode


if __name__ == '__main__':
    raise SystemExit(main())
