"""Regression checks for scene selection, legacy CLI isolation and portable assets."""
import json
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import patch

from scenes.cli import dispatch
from scenes.scene_registry import ROOT, design_info, get_design, load_registry, project_path


class SceneIntegrationTests(unittest.TestCase):
    def test_five_scene_ids_have_the_requested_sources(self):
        rows = load_registry()
        self.assertEqual(set(rows), {f"D{i:03}" for i in range(1, 6)})
        self.assertIn("humanoidmimicgen", rows["D001"]["source"])
        self.assertIn("g1-manipulation-challenge", rows["D002"]["source"])
        self.assertIn("IsaacLab-Arena", rows["D003"]["source"])
        self.assertIn("humanoid-loading-factory-sim", rows["D004"]["source"])
        self.assertIn("IsaacLabEvalTasks", rows["D005"]["source"])
        for row in rows.values():
            self.assertEqual(row["robot"], "g129")

    def test_old_task_cli_is_not_intercepted(self):
        self.assertFalse(dispatch(["--task", "Isaac-PickPlace-Cylinder-G129-Dex1-Joint"]))
        self.assertFalse(dispatch(["--task=Isaac-PickPlace-Cylinder-G129-Dex1-Joint"]))
        self.assertFalse(dispatch(["--action_source", "dds"]))

    def test_legacy_d001_still_selects_its_original_task(self):
        with patch("sys.argv", ["sim_main.py"]):
            self.assertFalse(dispatch(["--legacy-design-id", "D001", "--device", "cpu"]))
            self.assertIn("--task", sys.argv)
            self.assertNotIn("--legacy-design-id", sys.argv)

    def test_ambiguous_scene_and_task_are_rejected(self):
        for token in (["--task", "Original"], ["--task=Original"]):
            with self.assertRaisesRegex(ValueError, "either --task or --design-id"):
                dispatch(["--design-id", "D002", *token])

    def test_information_cli_runs_without_isaac_or_dds_imports(self):
        result = subprocess.run([sys.executable, str(ROOT / "sim_main.py"), "--design-info", "D004"],
                                capture_output=True, text=True, check=True)
        info = json.loads(result.stdout)
        self.assertEqual(info["design_id"], "D004")
        self.assertTrue(info["assets_present"])
        result = subprocess.run([sys.executable, str(ROOT / "sim_main.py"), "--list-designs"],
                                capture_output=True, text=True, check=True)
        for design in load_registry():
            self.assertIn(design, result.stdout)

    def test_missing_assets_cannot_be_reported_present(self):
        for key in load_registry():
            self.assertTrue(design_info(key)["assets_present"], key)

    def test_registry_paths_cannot_escape_the_project(self):
        with self.assertRaisesRegex(ValueError, "inside the project"):
            project_path("../../etc/passwd")
        with self.assertRaisesRegex(ValueError, "inside the project"):
            project_path("/etc/passwd")

    def test_no_upstream_models_or_pipelines_were_copied(self):
        banned = {".onnx", ".pt", ".pth", ".ckpt", ".hdf5", ".mp4", ".urdf", ".py"}
        for path in (ROOT / "usd/imported_scenes").rglob("*"):
            self.assertNotIn(path.suffix.lower(), banned, path)
            self.assertNotIn(path.name, {".git", "datasets", "training", "wandb"}, path)


try:
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, UsdUtils
    HAS_USD = True
except ImportError:
    HAS_USD = False


@unittest.skipUnless(HAS_USD, "USD inspection requires usd-core or Isaac Sim's pxr")
class PortableUSDTests(unittest.TestCase):
    def test_all_scene_dependencies_are_local_and_present(self):
        for key, row in load_registry().items():
            layers, assets, missing = UsdUtils.ComputeAllDependencies(str(project_path(row["scene"])))
            self.assertEqual(missing, [], key)
            for layer in layers:
                self.assertTrue(Path(layer.realPath).resolve().is_relative_to(ROOT), layer.realPath)
            for asset in assets:
                self.assertTrue(Path(asset).is_file(), asset)
                self.assertTrue(Path(asset).resolve().is_relative_to(ROOT), asset)

    def test_environment_has_no_robot_or_articulation(self):
        for key, row in load_registry().items():
            stage = Usd.Stage.Open(str(project_path(row["scene"])))
            self.assertEqual(UsdGeom.GetStageMetersPerUnit(stage), 1.0)
            self.assertEqual(UsdGeom.GetStageUpAxis(stage), "Z")
            for prim in stage.Traverse():
                self.assertFalse(prim.HasAPI(UsdPhysics.ArticulationRootAPI), str(prim.GetPath()))
                self.assertFalse(prim.IsA(UsdPhysics.Joint), str(prim.GetPath()))
                self.assertNotIn("robot", str(prim.GetPath()).lower())
                self.assertNotIn("agv", str(prim.GetPath()).lower())

    def test_d002_cylinder_is_supported_by_source_table(self):
        stage = Usd.Stage.Open(str(project_path(get_design("D002")["scene"])))
        bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy"])
        table = bbox.ComputeWorldBound(stage.GetPrimAtPath("/Scene/SourceTable/table_top")).ComputeAlignedRange()
        obj = bbox.ComputeWorldBound(stage.GetPrimAtPath("/Scene/Object")).ComputeAlignedRange()
        self.assertAlmostEqual(obj.GetMin()[2], table.GetMax()[2], places=4)

    def test_factory_contains_exactly_one_original_cell(self):
        stage = Usd.Stage.Open(str(project_path(get_design("D004")["scene"])))
        machines = [p for p in stage.Traverse() if p.HasAttribute("factory:machineNumber")]
        racks = [p for p in stage.Traverse() if p.HasAttribute("factory:rackRole")]
        self.assertEqual(len(machines), 2)
        self.assertEqual(len(racks), 2)
        self.assertEqual({p.GetAttribute("factory:cellNumber").Get() for p in machines + racks}, {1})

    def test_galileo_props_are_supported_by_the_original_furniture(self):
        stage = Usd.Stage.Open(str(project_path(get_design("D003")["scene"])))
        bbox = UsdGeom.BBoxCache(0, ["default", "render"])
        obj = bbox.ComputeWorldBound(stage.GetPrimAtPath("/Scene/Object")).ComputeAlignedRange()
        shelf = stage.GetPrimAtPath("/Scene/Galileo/TaskAssets/shelf/SM_OpenIndustrialSteelShelving_A03_01/SM_OpenIndustrialSteelShelving_A01_Shelf")
        transform = UsdGeom.XformCache().GetLocalToWorldTransform(shelf)
        levels = [transform.Transform(Gf.Vec3d(point))[2] for point in UsdGeom.Mesh(shelf).GetPointsAttr().Get()]
        self.assertLess(min(abs(obj.GetMin()[2] - height) for height in levels), .004)
        table = bbox.ComputeWorldBound(stage.GetPrimAtPath("/Scene/Galileo/TaskAssets/table")).ComputeAlignedRange()
        container = bbox.ComputeWorldBound(stage.GetPrimAtPath("/Scene/SortingBin")).ComputeAlignedRange()
        self.assertAlmostEqual(container.GetMin()[2], table.GetMax()[2], delta=.003)

    def test_portable_materials_keep_decal_opacity_and_matte_table(self):
        stage = Usd.Stage.Open(str(project_path(get_design("D003")["scene"])))
        decal = UsdShade.Shader(stage.GetPrimAtPath("/Scene/Galileo/BackgroundAssets/boxes/dgx_box/box/Looks/M_MultiDepthBox_Decal_01/Surface"))
        self.assertTrue(decal.GetInput("opacity").HasConnectedSource())
        stage = Usd.Stage.Open(str(project_path(get_design("D005")["scene"])))
        table = UsdShade.Shader(stage.GetPrimAtPath("/Scene/ExhaustTable/Materials/opaque__metal__chrome_scratched_a/Surface"))
        self.assertEqual(table.GetInput("metallic").Get(), 0)
        self.assertFalse(table.GetInput("metallic").HasConnectedSource())


if __name__ == "__main__":
    unittest.main()
