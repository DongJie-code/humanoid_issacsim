"""Read and validate the small JSON-compatible YAML scenario registry."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REGISTRY_PATH = Path(__file__).with_name('demo_registry.yaml')
FIELDS = {'name', 'description', 'backend', 'robot', 'end_effector', 'task_id',
          'scene', 'entrypoint', 'source_reference', 'control_mode', 'wholebody',
          'camera', 'status', 'required_assets'}
STATUS = {'stable', 'experimental', 'loadable', 'reference_only'}


def load_registry(path=REGISTRY_PATH):
    entries = json.loads(Path(path).read_text(encoding='utf-8'))
    if not isinstance(entries, dict) or not entries:
        raise ValueError('Empty or malformed demo registry')
    task_ids = set()
    for design_id, row in entries.items():
        if not design_id.startswith('D') or not design_id[1:].isdigit():
            raise ValueError(f'Invalid Design ID {design_id!r}')
        missing = FIELDS - row.keys()
        if missing or row['status'] not in STATUS or not isinstance(row['required_assets'], list):
            raise ValueError(f'Invalid {design_id}: missing={sorted(missing)} status={row.get("status")}')
        if row['task_id'] in task_ids:
            raise ValueError(f'Duplicate task ID: {row["task_id"]}')
        task_ids.add(row['task_id'])
    return entries


def get_design(design_id):
    entries = load_registry()
    try:
        return entries[design_id.upper()]
    except KeyError as exc:
        raise ValueError(f'Unknown Design ID {design_id!r}; use --list-designs') from exc
