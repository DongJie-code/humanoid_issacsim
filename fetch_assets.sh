#!/usr/bin/env bash
# Fetch the original Unitree asset bundle on a fresh checkout.
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$project_root"
bundle_dir="$project_root/unitree_sim_isaaclab_usds"

if [[ -e "$project_root/assets" ]]; then
    python3 "$project_root/tools/organize_assets.py"
    echo "assets/ already exists; keeping the current models and external demo assets."
    exit 0
fi
if [[ -e "$bundle_dir" ]]; then
    echo "The download directory already exists: $bundle_dir" >&2
    echo "Inspect or move it before retrying; no files were removed." >&2
    exit 1
fi

git lfs install
git clone "https://huggingface.co/datasets/unitreerobotics/unitree_sim_isaaclab_usds" "$bundle_dir"
archive="$bundle_dir/assets.zip"
if [[ ! -f "$archive" ]] || [[ $(stat -c%s "$archive") -le 1073741824 ]]; then
    echo "The Unitree assets.zip download is missing or incomplete: $archive" >&2
    exit 1
fi

unzip -q "$archive" -d "$bundle_dir"
if [[ ! -d "$bundle_dir/assets" ]]; then
    echo "The asset archive did not contain an assets/ directory." >&2
    exit 1
fi
mv "$bundle_dir/assets" "$project_root/assets"
python3 "$project_root/tools/organize_assets.py"
rm -rf -- "$bundle_dir"
echo "Unitree assets are ready in $project_root/assets"
