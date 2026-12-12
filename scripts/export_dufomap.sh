#!/usr/bin/env bash
set -euo pipefail
scanner_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$scanner_workspace/scripts/system_ros_env.sh"
scanner_prepare_system_environment
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo '导出录包需要ROS 2 Humble，请在Ubuntu22.04扫描仪电脑运行。' >&2
  exit 2
fi
set +u
source /opt/ros/humble/setup.bash
if [[ -f "$scanner_workspace/install/local_setup.bash" ]]; then
  source "$scanner_workspace/install/local_setup.bash"
fi
set -u
exec /usr/bin/python3 "$scanner_workspace/scripts/export_dufomap.py" "$@"
