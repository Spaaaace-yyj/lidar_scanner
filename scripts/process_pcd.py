#!/usr/bin/env python3
"""Source-tree entry point for offline cloud cleaning and levelling."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/scanner_backend'))
from scanner_backend.cloud_processing import main

if __name__ == '__main__':
    raise SystemExit(main())
