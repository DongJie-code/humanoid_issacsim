#!/usr/bin/env python3
"""Compatibility command for the transport sensor dashboard replay."""
from pathlib import Path
import runpy
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

if __name__ == "__main__":
    runpy.run_module("visualization.dashboard", run_name="__main__")
else:
    from visualization.dashboard import TelemetryLog, TransportDashboard

    __all__ = ["TransportDashboard", "TelemetryLog"]
