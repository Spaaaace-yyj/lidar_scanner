#!/usr/bin/env bash
set -euo pipefail
scanner_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$scanner_workspace/scripts/system_ros_env.sh"
scanner_prepare_system_environment
if [[ ! -f "$scanner_workspace/install/local_setup.bash" ]]; then
  echo '请先执行 ./scripts/install_dependencies.sh 和 ./build.sh。' >&2
  exit 1
fi
set +u
source /opt/ros/humble/setup.bash
source "$scanner_workspace/install/local_setup.bash"
set -u
exec /usr/bin/python3 -m scanner_backend.app --aoa "$@"
