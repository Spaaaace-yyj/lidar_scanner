#!/usr/bin/env bash
set -euo pipefail
scanner_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$scanner_workspace/scripts/system_ros_env.sh"
scanner_prepare_system_environment
# Offline conversion needs numpy + PyYAML, not ROS or the DUFOMap environment.
exec /usr/bin/python3 "$scanner_workspace/scripts/export_navigation.py" "$@"
