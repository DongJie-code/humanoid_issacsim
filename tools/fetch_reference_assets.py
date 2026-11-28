#!/usr/bin/env python3
"""Fetch the small, pinned upstream assets used by the G1 design previews.

Downloads stay in the already ignored assets/ tree.  No reference repository is
cloned, and running this script never overwrites a differing local file.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from urllib.parse import quote
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / "assets" / "external"
REVISIONS = {
    "luckyrobots/g1-manipulation-challenge": "0e9d1f9b61772905c9f7997b527f221dc7800fc9",
    "NVlabs/humanoidmimicgen": "d82844dcec242c82d6b82628ccc45933c3ad5cbd",
    "Hazzzard-LYX/humanoid-loading-factory-sim": "2b79c7e6cc93d7bddd396a9167bece7b2f4a5c99",
}
NUCLEUS = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac/IsaacLab"
STAGING = NUCLEUS.replace("omniverse-content-production", "omniverse-content-staging")


def github(repo: str, path: str) -> str:
    return f"https://raw.githubusercontent.com/{repo}/{REVISIONS[repo]}/{quote(path, safe='/')}"


FILES = {
    "D002": [("luckyrobots/scene.xml", github("luckyrobots/g1-manipulation-challenge", "scene.xml")),
             ("luckyrobots/model_config.json", github("luckyrobots/g1-manipulation-challenge", "model_config.json"))],
    "D003": [("arena/galileo_locomanip.usd", f"{STAGING}/Arena/assets/background_library/galileo_locomanip/galileo_locomanip.usd"),
             ("arena/brown_box/brown_box.usd", f"{STAGING}/Arena/assets/object_library/brown_box/brown_box.usd"),
             ("nucleus/Mimic/exhaust_pipe_task/exhaust_pipe_assets/blue_sorting_bin.usd",
              f"{NUCLEUS}/Mimic/exhaust_pipe_task/exhaust_pipe_assets/blue_sorting_bin.usd")],
    "D004": [],
    "D005": [(f"nucleus/Mimic/exhaust_pipe_task/exhaust_pipe_assets/{name}.usd",
              f"{NUCLEUS}/Mimic/exhaust_pipe_task/exhaust_pipe_assets/{name}.usd")
             for name in ("table", "blue_exhaust_pipe", "blue_sorting_bin", "black_sorting_bin")],
    "D006": [],
}
for name in ("g1.xml", "walker.onnx", "walker.onnx.data", "croucher.onnx",
             "croucher.onnx.data", "rotator.onnx", "rotator.onnx.data",
             "right_reacher.onnx", "right_reacher.onnx.data"):
    FILES["D002"].append((f"luckyrobots/{name}",
                           github("luckyrobots/g1-manipulation-challenge", name)))
HMG = "humanoidmimicgen/locomanipulation/models/assets/objects/omniverse/locomanip"
for item, names in {
    "powerdrill_b01": ("meshes/drill_body.obj", "meshes/drill_battery.obj", "model.xml",
                       "textures/t_opaque_powerdrillsbody_b01_albedo.png",
                       "textures/t_opaque_powerdrillsbattery_b01_albedo.png"),
    "powerdrill_holder": ("meshes/powerdrill_holder.obj", "model.xml", "textures/powerdrill_holder.png"),
}.items():
    for name in names:
        path = f"{HMG}/{item}/{name}"
        FILES["D004"].append((f"humanoidmimicgen/{item}/{name}", github("NVlabs/humanoidmimicgen", path)))
for name in ("LICENSE", "LICENSES/ROBOCASA-MIT.txt", "THIRD_PARTY_NOTICES.md"):
    FILES["D004"].append((f"humanoidmimicgen/{name}", github("NVlabs/humanoidmimicgen", name)))

FACTORY = "biped_s62/工厂场景"
for name in ("料箱.STL", "料箱座.STL", "铝管.STL", "车床/meshes/base_link.STL",
             "车床/meshes/crush.STL", "车床/urdf/车床.urdf"):
    FILES["D006"].append((f"factory/{name}", github("Hazzzard-LYX/humanoid-loading-factory-sim", f"{FACTORY}/{name}")))
FILES["D006"].append(("factory/aluminum_tube.usd", github("Hazzzard-LYX/humanoid-loading-factory-sim", "assets/materials/aluminum_tube.usd")))

# The USD files above contain relative texture paths.  Preserve that directory
# layout locally so an offline Isaac Sim run does not silently lose materials.
for stem in ("t_corrugatedboxes_b01_tile01_albedo", "t_corrugatedboxes_b01_tile01_normal",
             "t_corrugatedboxes_b01_tile01_orm"):
    FILES["D003"].append((f"arena/brown_box/textures/{stem}.png",
                          f"{STAGING}/Arena/assets/object_library/brown_box/textures/{stem}.png"))
for stem in ("T_Plastic_Blue_A_Albedo", "T_Plastic_Blue_A_Normal", "T_Plastic_Blue_A_ORM"):
    FILES["D003"].append((f"nucleus/Mimic/nut_pour_task/nut_pour_assets/Textures/{stem}.png",
                          f"{NUCLEUS}/Mimic/nut_pour_task/nut_pour_assets/Textures/{stem}.png"))
for stem in ("T_gtc_sorting_exhaust_pipe_a_Albedo", "T_gtc_sorting_exhaust_pipe_a_Normal",
             "T_gtc_sorting_exhaust_pipe_a_ORM"):
    FILES["D005"].append((f"nucleus/Mimic/exhaust_pipe_task/exhaust_pipe_assets/textures/{stem}.png",
                          f"{NUCLEUS}/Mimic/exhaust_pipe_task/exhaust_pipe_assets/textures/{stem}.png"))
for stem in ("T_Plastic_Black_A_Albedo", "T_Plastic_Black_A_Normal", "T_Plastic_Black_A_ORM"):
    FILES["D005"].append((f"nucleus/Mimic/exhaust_pipe_task/exhaust_pipe_assets/textures/{stem}.png",
                          f"{NUCLEUS}/Mimic/exhaust_pipe_task/exhaust_pipe_assets/textures/{stem}.png"))
for stem in ("T_Plastic_Blue_A_Albedo", "T_Plastic_Blue_A_Normal", "T_Plastic_Blue_A_ORM",
             "T_Chrome_Scratched_A1_Albedo", "T_Chrome_Scratched_A1_Normal", "T_Chrome_Scratched_A1_ORM",
             "T_Metal_Fine_Painted_Steel_01_ORM", "T_Metal_Fine_Painted_Steel_01_albedo",
             "T_Metal_Fine_Painted_Steel_01_normal", "T_Rubber_BlackSmooth_A1_Albedo",
             "T_Rubber_BlackSmooth_A1_Normal", "T_Rubber_BlackSmooth_A1_ORM"):
    FILES["D005"].append((f"nucleus/Mimic/nut_pour_task/nut_pour_assets/Textures/{stem}.png",
                          f"{NUCLEUS}/Mimic/nut_pour_task/nut_pour_assets/Textures/{stem}.png"))
FILES["D005"].append(("nucleus/Mimic/nut_pour_task/nut_pour_assets/Materials/opaque__metal__chrome_scratched_a.mdl",
                      f"{NUCLEUS}/Mimic/nut_pour_task/nut_pour_assets/Materials/opaque__metal__chrome_scratched_a.mdl"))


def fetch(designs: list[str]) -> dict:
    manifest_path = DEST / "download_manifest.json"
    previous = json.loads(manifest_path.read_text()) if manifest_path.exists() else {"assets": []}
    prior_hashes = {item["path"]: item["sha256"] for item in previous["assets"]}
    records = {(item["design_id"], item["path"]): item for item in previous["assets"]}
    downloaded = {}
    for design in designs:
        for relative, url in FILES[design]:
            path = DEST / relative
            path.parent.mkdir(parents=True, exist_ok=True)
            if relative in downloaded:
                digest, size = downloaded[relative]
            elif path.exists():
                data = path.read_bytes()
                digest, size = hashlib.sha256(data).hexdigest(), len(data)
                expected = prior_hashes.get(str(path.relative_to(ROOT)))
                if expected and digest != expected:
                    raise RuntimeError(f"Local asset changed since download: {path}")
            else:
                request = Request(url, headers={"User-Agent": "unitree-isaaclab-asset-fetcher/1.0"})
                with urlopen(request, timeout=90) as response:
                    data = response.read()
                digest, size = hashlib.sha256(data).hexdigest(), len(data)
                path.write_bytes(data)
            downloaded[relative] = (digest, size)
            records[(design, str(path.relative_to(ROOT)))] = {
                "design_id": design, "path": str(path.relative_to(ROOT)),
                "source": url, "size": size, "sha256": digest}
            print(f"{design} {path.relative_to(ROOT)} ({size:,} bytes)", flush=True)
    return {"assets": list(records.values())}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--design-id", choices=sorted(FILES), action="append",
                        help="Fetch one design (may be repeated); default: all five")
    args = parser.parse_args()
    result = fetch(args.design_id or list(FILES))
    (DEST / "download_manifest.json").write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n")
    print(f"Manifest contains {len(result['assets'])} local files at {DEST}")


if __name__ == "__main__":
    main()
