"""Linux child supervisor: stop owned ROS process groups if the backend dies."""
import argparse
import os
import signal
import subprocess
import sys
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--parent-pid', type=int, required=True)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command
    if command and command[0] == '--':
        command = command[1:]
    if not command:
        return 2
    parent = args.parent_pid
    signal.signal(signal.SIGINT, lambda *_: None)
    signal.signal(signal.SIGTERM, lambda *_: None)
    # PR_SET_PDEATHSIG tracks the creating *thread* on Linux. ROS processes are
    # launched by short-lived operation threads, so that signal would stop a
    # healthy mapper when initialization finishes. Track the parent PID instead.
    if os.getppid() != parent:
        return 1
    child = subprocess.Popen(command)
    death = False
    deadline = None
    stage = 0
    while child.poll() is None:
        if not death and os.getppid() != parent:
            death = True
            os.killpg(os.getpgrp(), signal.SIGINT)
            deadline = time.monotonic() + 20
        if death:
            if time.monotonic() > deadline:
                os.killpg(os.getpgrp(), signal.SIGTERM if stage == 0 else signal.SIGKILL)
                stage += 1
                deadline = time.monotonic() + 3
        time.sleep(0.05)
    return child.returncode if child.returncode >= 0 else 128 - child.returncode


if __name__ == '__main__':
    raise SystemExit(main())
