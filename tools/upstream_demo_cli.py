#!/usr/bin/env python3
"""Compatibility command for the modular upstream integration launcher."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integrations.upstream.cli import main


if __name__ == "__main__":
    main()
