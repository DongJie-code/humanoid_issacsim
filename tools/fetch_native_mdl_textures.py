#!/usr/bin/env python3
"""Complete the original MDL texture mirror without editing USD or materials."""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import hashlib
import json
from pathlib import Path
import sys
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integrations.upstream.native_catalog import REFERENCE_ROOT
from integrations.upstream.native_materials import mdl_texture_dependencies


def fetch(path, url):
    if not path.is_file() or not path.stat().st_size:
        with urlopen(Request(url, headers={"User-Agent": "unitree-native-scene-mirror/1.0"}), timeout=60) as response:
            content = response.read()
        if not content:
            raise RuntimeError(f"Empty original texture: {url}")
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix(path.suffix + ".download")
        temporary.write_bytes(content)
        temporary.replace(path)
    return {"path": str(path), "url": url, "bytes": path.stat().st_size,
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mirror", type=Path, default=REFERENCE_ROOT / "nucleus")
    parser.add_argument("--check", action="store_true", help="List missing textures without downloading.")
    args = parser.parse_args()
    if not args.mirror.is_dir():
        parser.error(f"Original USD mirror missing: {args.mirror}")
    deps = {}
    for path in args.mirror.rglob("*.mdl"):
        deps.update(mdl_texture_dependencies(path, args.mirror))
    missing = [str(path) for path in deps if not path.is_file() or not path.stat().st_size]
    if args.check:
        print(json.dumps({"textures": len(deps), "missing": missing}, indent=2))
        return bool(missing)
    records, failures = [], []
    with ThreadPoolExecutor(max_workers=6) as pool:
        pending = {pool.submit(fetch, path, url): url for path, url in deps.items()}
        for future in as_completed(pending):
            try:
                record = future.result()
                records.append(record)
                print(f'MDL_TEXTURE {record["path"]} {record["bytes"]}', flush=True)
            except Exception as exc:
                failures.append({"url": pending[future], "error": str(exc)})
    manifest = args.mirror / "native_mdl_texture_manifest.json"
    manifest.write_text(json.dumps({"assets": sorted(records, key=lambda row: row["path"]),
                                    "failures": failures}, indent=2) + "\n")
    print(f"NATIVE_MDL_TEXTURES files={len(records)} failures={len(failures)} manifest={manifest}")
    return bool(failures)


if __name__ == "__main__":
    raise SystemExit(main())
