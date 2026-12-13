#!/usr/bin/env python3
"""Source-tree entry point, also available as scanner_nav_export after colcon."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/scanner_backend'))
from scanner_backend.navigation_export import main

if __name__ == '__main__':
    raise SystemExit(main())
