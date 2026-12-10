#!/usr/bin/env bash
set -euo pipefail
scanner_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$scanner_workspace"
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo '需要先安装 Ubuntu 22.04 / ROS 2 Humble。参见 docs/05_deployment.md。' >&2
  exit 1
fi
export PATH="/usr/bin:/bin:$PATH"
set +u
source /opt/ros/humble/setup.bash
set -u
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-1}"
export MAKEFLAGS="${MAKEFLAGS:--j1}"
exec colcon build --executor sequential "$@" --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DBUILD_TESTING=OFF
