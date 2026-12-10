#!/usr/bin/env bash
set -euo pipefail
scanner_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$scanner_workspace"
export PYTHONPATH="$scanner_workspace/src/scanner_backend${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 -m unittest discover -s src/scanner_backend/test -v
