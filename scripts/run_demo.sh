#!/usr/bin/env bash
set -euo pipefail
scanner_script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$scanner_script_dir/start_scanner.sh" --demo --project-root "$HOME/LidarScannerDemoProjects" "$@"
