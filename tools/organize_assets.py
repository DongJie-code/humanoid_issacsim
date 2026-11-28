#!/usr/bin/env python3
"""Place Unitree assets by role while preserving the original asset paths.

The downloadable Unitree bundle uses ``objects/`` and ``model/``.  Keep
relative compatibility symlinks so older task configurations and user scripts
continue to load after the canonical directories are renamed.
"""

import os
from pathlib import Path


ASSETS = Path(__file__).resolve().parents[1] / "assets"


def organize(old_name: str, new_name: str, *, optional: bool = False) -> None:
    old = ASSETS / old_name
    new = ASSETS / new_name
    if old.is_symlink():
        if not new.is_dir() or old.resolve() != new.resolve():
            raise RuntimeError(f"Unexpected asset symlink: {old}")
    elif old.is_dir():
        if new.exists():
            raise RuntimeError(f"Both {old} and {new} exist; resolve before moving assets")
        old.rename(new)
        old.symlink_to(os.path.relpath(new, old.parent), target_is_directory=True)
    elif new.is_dir():
        old.parent.mkdir(parents=True, exist_ok=True)
        old.symlink_to(os.path.relpath(new, old.parent), target_is_directory=True)
    elif optional:
        return
    else:
        raise FileNotFoundError(f"Neither {old} nor {new} exists; download Unitree assets first")
    print(f"ASSET_DIR {new.relative_to(ASSETS.parent)}; legacy alias {old.relative_to(ASSETS.parent)}")


if __name__ == "__main__":
    organize("objects", "environments")
    organize("model", "policies")
    organize("external/converted", "scenario_props", optional=True)
