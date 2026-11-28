#!/usr/bin/env bash
# Start the visual transport demo and record both scene and browser as MP4.
set -euo pipefail
record_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$record_root"
record_python="${UNITREE_PYTHON:-/home/arts/anaconda3/envs/unitree_sim_env/bin/python}"
if [[ ! -x "$record_python" ]]; then
    echo "Set UNITREE_PYTHON to the Isaac Lab environment's Python executable." >&2
    exit 1
fi
mkdir -p outputs/recordings
record_dir="$(mktemp -d "outputs/recordings/$(date +%Y%m%d_%H%M%S)_XXXXXX")"
echo "视频保存目录：$record_root/$record_dir"
echo "网页看板：http://127.0.0.1:8765（使用 --dashboard-port 可更改）"
echo "演示完成自动保存；提前停止请按 Ctrl+C，等待视频写入完成。"
exec "$record_python" scripted_pick_place_demo.py \
    --transport --device cpu --enable_cameras --hold-seconds 5 \
    --record-dir "$record_dir" --telemetry-file "$record_dir/telemetry.jsonl" "$@"
