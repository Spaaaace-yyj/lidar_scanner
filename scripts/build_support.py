#!/usr/bin/env python3
"""Keep generated ROS interfaces on one Python ABI; archive incompatible output."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import re
import shutil
import sys
import uuid


def incompatible_artifacts(workspace, executable, version):
    workspace = Path(workspace)
    expected = Path(executable).resolve()
    reasons = []
    for cache in (workspace / 'build').glob('**/CMakeCache.txt'):
        for line in cache.read_text(errors='replace').splitlines():
            match = re.match(r'(?:_?Python3|Python|PYTHON)_EXECUTABLE(?::[^=]*)?=(.+)', line)
            if match and Path(match[1]).resolve() != expected:
                reasons.append(str(cache.relative_to(workspace)) + ': ' + match[1])
    install = workspace / 'install'
    for path in install.glob('**/python*'):
        match = re.fullmatch(r'python(\d+\.\d+)', path.name)
        if match and path.is_dir() and match[1] != version:
            reasons.append(str(path.relative_to(workspace)))
    abi = version.replace('.', '')
    for path in install.glob('**/*.cpython-*.so'):
        match = re.search(r'\.cpython-(\d+)[a-z]*-', path.name)
        if match and match[1] != abi:
            reasons.append(str(path.relative_to(workspace)))
    return list(dict.fromkeys(reasons))


def archive_outputs(workspace, reasons):
    workspace = Path(workspace)
    present = [workspace / name for name in ['build', 'install', 'log']
               if (workspace / name).exists() or (workspace / name).is_symlink()]
    if not present:
        return None
    root = workspace / 'build-backups'
    root.mkdir(exist_ok=True)
    (root / 'COLCON_IGNORE').touch()
    destination = root / (datetime.now().strftime('%Y%m%d_%H%M%S_') + uuid.uuid4().hex[:8])
    destination.mkdir()
    (destination / 'backup.json').write_text(json.dumps({
        'python': sys.executable, 'version': sys.version, 'reasons': reasons,
        'directories': [path.name for path in present],
    }, ensure_ascii=False, indent=2) + '\n')
    moved = []
    try:
        for path in present:
            shutil.move(str(path), str(destination / path.name))
            moved.append(path)
    except Exception:
        # Restore successfully moved directories if a later rename fails.
        for path in reversed(moved):
            shutil.move(str(destination / path.name), str(path))
        raise
    return destination


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('workspace', type=Path)
    parser.add_argument('--fresh', action='store_true')
    args = parser.parse_args()
    version = f'{sys.version_info.major}.{sys.version_info.minor}'
    reasons = incompatible_artifacts(args.workspace, sys.executable, version)
    if args.fresh or reasons:
        if args.fresh: reasons.insert(0, '用户指定 --fresh')
        for reason in reasons[:8]: print('需要重新构建：' + reason)
        backup = archive_outputs(args.workspace, reasons)
        if backup: print('旧构建已备份到：' + str(backup))
    print('构建 Python：' + sys.executable + ' (' + version + ')', flush=True)


if __name__ == '__main__':
    main()
