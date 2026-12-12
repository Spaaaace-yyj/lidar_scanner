#!/usr/bin/env bash
set -euo pipefail
scanner_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
scanner_dufo_python="${SCANNER_DUFOMAP_PYTHON:-$HOME/.venvs/lidar-dufomap/bin/python}"
if [[ ! -x "$scanner_dufo_python" ]]; then
  echo '缺少DUFOMap独立环境，请按docs/09_dufomap.md创建 ~/.venvs/lidar-dufomap。' >&2
  exit 2
fi
source "$scanner_workspace/scripts/system_ros_env.sh"
scanner_prepare_system_environment
exec "$scanner_dufo_python" "$scanner_workspace/scripts/run_dufomap.py" "$@"
