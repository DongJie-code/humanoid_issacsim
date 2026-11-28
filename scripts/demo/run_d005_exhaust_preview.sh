#!/usr/bin/env bash
set -euo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$repo_root"
exec "${UNITREE_PYTHON:-python}" sim_main.py --design-id D005 --preview-only "$@"
