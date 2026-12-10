#!/usr/bin/env bash
set -euo pipefail
scanner_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$scanner_workspace/install/setup.bash" ]]; then
  echo '软件尚未构建，请先运行仓库根目录的 ./build.sh。' >&2
  exit 1
fi
source "$scanner_workspace/scripts/system_ros_env.sh"
scanner_prepare_system_environment
set +u
source /opt/ros/humble/setup.bash
source "$scanner_workspace/install/local_setup.bash"
set -u
exec "$scanner_workspace/install/scanner_ui/lib/scanner_ui/scanner_ui" "$@"
