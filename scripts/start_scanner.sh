#!/usr/bin/env bash
set -euo pipefail
scanner_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$scanner_workspace/install/setup.bash" ]]; then
  echo '软件尚未构建，请先运行仓库根目录的 ./build.sh。' >&2
  exit 1
fi
export PATH="/usr/bin:/bin:$PATH"
set +u
source /opt/ros/humble/setup.bash
source "$scanner_workspace/install/setup.bash"
set -u
exec "$scanner_workspace/install/scanner_ui/lib/scanner_ui/scanner_ui" "$@"
