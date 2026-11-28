"""Native source fidelity, recording-clock and dispatch regressions."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from integrations.upstream import native_catalog as catalog
from integrations.upstream.native_evidence import NativeEvidence
from integrations.upstream.native_isaac_baseline import local_asset
from integrations.upstream.native_materials import PROD, mdl_texture_dependencies
from scenes.cli import dispatch


class NativeBaselineTests(unittest.TestCase):
    def test_original_robots_and_subscenes_remain_distinct(self):
        self.assertEqual(set(catalog.load_catalog()), {f"D{i:03}" for i in range(1, 6)})
        self.assertIn("GR1-T2", catalog.get_native("D005")["robot"])
        self.assertIn("12 Biped S62", catalog.get_native("D004")["robot"])
        self.assertEqual(catalog.get_native("D005", "nut")["source"], "eval_nut")
        for design in catalog.load_catalog():
            self.assertEqual(catalog.get_native(design)["variant"], "native")
        with self.assertRaises(ValueError):
            catalog.get_native("D002", "nut")

    def test_native_dispatch_forwards_subscene_and_does_not_load_g1_version(self):
        with patch("scenes.cli.os.execv", side_effect=SystemExit) as launch:
            with self.assertRaises(SystemExit):
                dispatch(["--native-design-id", "d005", "--subscene", "nut", "--headless"])
        command = launch.call_args.args[1]
        self.assertEqual(Path(command[1]).name, "native_scene_cli.py")
        self.assertEqual(command[2:], ["--design-id", "D005", "--subscene", "nut", "--headless"])
        for token in (["--task", "OldTask"], ["--task=OldTask"]):
            with self.assertRaises(ValueError):
                dispatch(["--native-design-id", "D001", *token])
        self.assertFalse(dispatch(["--task", "OldTask"]))

    def test_source_robot_urls_are_mirrored_as_well_as_scene_urls(self):
        paths = ["Robots/FourierIntelligence/GR-1/model.usd", "IsaacLab/Arena/room.usd"]
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for relative in paths:
                target = root / "nucleus" / relative
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(b"original test asset")
            with patch("integrations.upstream.native_isaac_baseline.REFERENCE_ROOT", root):
                for relative in paths:
                    self.assertEqual(local_asset(PROD + relative), str(root / "nucleus" / relative))
                self.assertEqual(local_asset("/already/local/source.usd"), "/already/local/source.usd")
                with self.assertRaises(FileNotFoundError):
                    local_asset(PROD + "Robots/missing.usd")

    def test_mdl_defaults_add_dependencies_not_visible_in_usd_references(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            mdl = root / "Materials" / "original.mdl"
            mdl.parent.mkdir()
            original = 'diffuse_texture: texture_2d("./Textures/Wood.png");\nnormalmap_texture: texture_2d("../Normal.jpg");'
            mdl.write_text(original)
            self.assertEqual(mdl_texture_dependencies(mdl, root), {
                root / "Materials/Textures/Wood.png": PROD + "Materials/Textures/Wood.png",
                root / "Normal.jpg": PROD + "Normal.jpg"})
            self.assertEqual(mdl.read_text(), original)
            mdl.write_text('texture_2d("../../../outside.png")')
            with self.assertRaises(ValueError):
                mdl_texture_dependencies(mdl, root)

    def test_50_hz_source_produces_four_seconds_of_20_fps_video(self):
        import cv2
        import numpy as np
        with tempfile.TemporaryDirectory() as directory:
            report = {"status": "PASS", "errors": []}
            evidence = NativeEvidence(directory, report)
            rgb = np.zeros((32, 48, 3), dtype=np.uint8)
            rgb[:, :24] = 180
            for index in range(1, 201):
                evidence.capture(rgb, index * .02, {"step": index})
            evidence.close()
            self.assertEqual(report["video_frames"], 80)
            self.assertEqual(report["video_duration"], 4.0)
            cap = cv2.VideoCapture(str(Path(directory) / "native.mp4"))
            try:
                self.assertEqual(int(cap.get(cv2.CAP_PROP_FRAME_COUNT)), 80)
                self.assertEqual(cap.get(cv2.CAP_PROP_FPS), 20)
                self.assertTrue(cap.read()[0])
            finally:
                cap.release()
            timestamps = [json.loads(line)["simulation_time"] for line in (Path(directory) / "state.jsonl").read_text().splitlines()]
            self.assertEqual(len(timestamps), 80)
            self.assertAlmostEqual(timestamps[-1] - timestamps[0], 3.96)
            with self.assertRaises(FileExistsError):
                NativeEvidence(directory, {})

    def test_no_frames_is_failure_and_blank_frames_are_rejected(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as directory:
            report = {"status": "PASS"}
            evidence = NativeEvidence(directory, report)
            with self.assertRaises(RuntimeError):
                evidence.capture(np.zeros((32, 48, 3), dtype=np.uint8), .02, {})
            evidence.close()
            self.assertEqual(report["status"], "FAIL")
            self.assertEqual(json.loads((Path(directory) / "validation.json").read_text())["status"], "FAIL")

    def test_metadata_requires_actual_evidence_for_current_source_commit(self):
        rows = catalog.load_catalog()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "lucky").mkdir()
            pointer = root / "outputs/native_baselines/lucky/latest.json"
            pointer.parent.mkdir(parents=True)
            report_path = root / "recording/validation.json"
            report_path.parent.mkdir()
            report = {"status": "PASS", "source_commit": "abc", "source_files_unchanged": True, "video_frames": 80}
            report_path.write_text(json.dumps(report))
            pointer.write_text(json.dumps({"source_commit": "abc", "status": "PASS", "report": str(report_path)}))
            with patch.object(catalog, "ROOT", root), patch.object(catalog, "REFERENCE_ROOT", root), \
                 patch.object(catalog, "load_catalog", return_value=rows), \
                 patch.object(catalog.subprocess, "check_output", return_value="abc\n"):
                self.assertEqual(catalog.native_info("D002")["validation"], "EVIDENCE MISSING")
                (report_path.parent / "native.mp4").write_bytes(b"video placeholder for metadata-only check")
                self.assertEqual(catalog.native_info("D002")["validation"], "PASS")
                report["source_commit"] = "older"
                report_path.write_text(json.dumps(report))
                self.assertEqual(catalog.native_info("D002")["validation"], "NOT RUN")
                report_path.unlink()
                self.assertEqual(catalog.native_info("D002")["validation"], "NOT RUN")


if __name__ == "__main__":
    unittest.main()
