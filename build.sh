#!/usr/bin/env bash
set -euo pipefail
scanner_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$scanner_workspace"
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo '需要先安装 Ubuntu 22.04 / ROS 2 Humble。参见 docs/05_deployment.md。' >&2
  exit 1
fi
source "$scanner_workspace/scripts/system_ros_env.sh"
scanner_prepare_system_environment
if [[ ! -x /usr/bin/colcon ]]; then
  echo '缺少系统 colcon，请运行 ./scripts/install_dependencies.sh。' >&2
  exit 1
fi
if [[ "$(/usr/bin/python3 -c 'import sys; print(sys.version_info[:2] == (3, 10))')" != True ]]; then
  echo '本版本要求 Ubuntu 22.04 的系统 Python 3.10。' >&2
  exit 1
fi
set +u
source /opt/ros/humble/setup.bash
set -u
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-1}"
export MAKEFLAGS="${MAKEFLAGS:--j1}"
scanner_fresh=()
if [[ "${1:-}" == --fresh ]]; then
  scanner_fresh=(--fresh)
  shift
fi
/usr/bin/python3 "$scanner_workspace/scripts/build_support.py" "$scanner_workspace" "${scanner_fresh[@]}"
/usr/bin/colcon build --executor sequential "$@" --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DBUILD_TESTING=OFF \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DPython_EXECUTABLE=/usr/bin/python3 -DPython3_FIND_VIRTUALENV=STANDARD \
  -DPython3_ROOT_DIR=/usr
set +u
source "$scanner_workspace/install/local_setup.bash"
set -u
/usr/bin/python3 "$scanner_workspace/scripts/check_ros_interfaces.py"
