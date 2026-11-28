"""Portable scene metadata, readable without starting Isaac Sim."""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REGISTRY_PATH = ROOT / "configs/scene_registry.yaml"


def project_path(value: str) -> Path:
    path = (ROOT / value).resolve()
    if not path.is_relative_to(ROOT):
        raise ValueError(f"Asset path must stay inside the project: {value}")
    return path


def load_registry(path=REGISTRY_PATH):
    # JSON is a YAML subset, avoiding a dependency for the information CLI.
    rows = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(rows, dict) or not rows:
        raise ValueError("The scene registry must be a nonempty mapping")
    for key, row in rows.items():
        if key not in {f"D{i:03}" for i in range(1, 6)}:
            raise ValueError(f"Invalid scene Design ID: {key}")
        required = {"name", "source", "robot", "scene", "imported_assets", "status", "robot_pose", "camera"}
        if required - row.keys() or row["robot"] != "g129":
            raise ValueError(f"Invalid scene registry entry: {key}")
        project_path(row["scene"])
        for asset in row["imported_assets"]:
            project_path(asset)
        if len(row["robot_pose"]["position"]) != 3 or len(row["robot_pose"]["rotation"]) != 4:
            raise ValueError(f"Invalid G1 pose: {key}")
        for field in ("eye", "target"):
            if len(row["camera"][field]) != 3:
                raise ValueError(f"Invalid scene camera: {key}")
    return rows


def get_design(design_id: str):
    try:
        return load_registry()[design_id.upper()]
    except KeyError as exc:
        raise ValueError(f"Unknown scene {design_id!r}; use --list-designs (D001–D005)") from exc


def design_info(design_id: str):
    row = get_design(design_id)
    scene = project_path(row["scene"])
    return {"design_id": design_id.upper(), **row, "scene_path": str(scene),
            "assets_present": all(project_path(x).is_file() for x in [row["scene"], *row["imported_assets"]])}
