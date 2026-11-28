#!/usr/bin/env python3
"""Build scene-only USDs from selected files in existing reference checkouts.

Run with a Python containing usd-core. This tool does not import any upstream
Python package, controller, robot, dataset or policy. Outputs are local assets;
licenses and SHA-256 provenance are recorded alongside each scene.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, UsdUtils, Vt

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "usd/imported_scenes"
SOURCES = {
    "D001": ("d001_humanoidmimicgen", "HumanoidMimicGen Industrial Scene", "NVlabs/humanoidmimicgen", "hmg"),
    "D002": ("d002_g1_pickplace", "G1 Table Pick-and-Place Scene", "luckyrobots/g1-manipulation-challenge", "lucky"),
    "D003": ("d003_galileo_loco", "G1 Galileo Loco-Manipulation Scene", "isaac-sim/IsaacLab-Arena", "arena_0_1"),
    "D004": ("d004_factory_loading", "G1 Factory Machine Loading Scene", "Hazzzard-LYX/humanoid-loading-factory-sim", "factory"),
    "D005": ("d005_industrial_sorting", "G1 Industrial Part Sorting Scene", "isaac-sim/IsaacLabEvalTasks", "eval"),
}
manifest = []
directory = None


def safe_name(name):
    return re.sub(r"[^a-zA-Z0-9_]", "_", name)


def record_file(src, dst, modified=False):
    manifest.append({"source_path": str(src), "imported_file": str(dst.relative_to(ROOT)),
                     "sha256": hashlib.sha256(dst.read_bytes()).hexdigest(), "modified": modified})


def copy_asset(src, subdir="textures"):
    src = Path(src)
    if not src.is_file():
        raise FileNotFoundError(src)
    digest = hashlib.sha256(src.read_bytes()).hexdigest()[:10]
    dst = directory / subdir / f"{src.stem}_{digest}{src.suffix}"
    dst.parent.mkdir(parents=True, exist_ok=True)
    if not dst.exists():
        shutil.copy2(src, dst)
    if not any(x["imported_file"] == str(dst.relative_to(ROOT)) for x in manifest):
        record_file(src, dst)
    return dst


def stage_new(path):
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, "Z")
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/Scene")
    stage.SetDefaultPrim(root.GetPrim())
    return stage


def transform(prim, pos=(0, 0, 0), quat=None, scale=None):
    xf = UsdGeom.Xformable(prim)
    xf.AddTranslateOp(opSuffix="placement").Set(Gf.Vec3d(*map(float, pos)))
    if quat is not None:
        xf.AddOrientOp(opSuffix="placement").Set(Gf.Quatf(float(quat[0]), Gf.Vec3f(*map(float, quat[1:]))))
    if scale is not None:
        xf.AddScaleOp(opSuffix="placement").Set(Gf.Vec3f(*map(float, scale)))


def material(stage, name, rgba=(0.6, 0.6, 0.6, 1), texture=None, metallic=0.0):
    mat = UsdShade.Material.Define(stage, "/Scene/Looks/" + safe_name(name))
    shader = UsdShade.Shader.Define(stage, str(mat.GetPath()) + "/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*map(float, rgba[:3])))
    # Static inspection assets are opaque, including the table's pale top.
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.5)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    if texture:
        tex = UsdShade.Shader.Define(stage, str(mat.GetPath()) + "/Albedo")
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(os.path.relpath(texture, directory)))
        tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        reader = UsdShade.Shader.Define(stage, str(mat.GetPath()) + "/UV")
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)
        tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
        tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        shader.GetInput("diffuseColor").ConnectToSource(tex.ConnectableAPI(), "rgb")
    return mat


def bind(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def box(stage, path, center, size, mat, collision=True):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    transform(cube.GetPrim(), center, scale=size)
    bind(cube.GetPrim(), mat)
    if collision:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube.GetPrim()


def ground_lights(stage, size=12.0):
    gray = material(stage, "Floor", (0.29, 0.32, 0.35, 1))
    box(stage, "/Scene/Ground", (0, 0, -0.025), (size, size, 0.05), gray)
    dome = UsdLux.DomeLight.Define(stage, "/Scene/Lights/Dome")
    # A small authored studio environment gives imported chrome a real
    # reflection source; an untextured dome leaves those surfaces black.
    envmap = directory / "textures/studio_environment.png"
    envmap.parent.mkdir(parents=True, exist_ok=True)
    latitude = np.linspace(0, 1, 256)[:, None, None]
    sky = np.array([210, 220, 235])[None, None, :]
    floor = np.array([130, 140, 150])[None, None, :]
    rgb = np.repeat(sky * (1 - latitude) + floor * latitude, 512, axis=1)
    Image.fromarray(rgb.astype(np.uint8)).save(envmap)
    record_file("tools/import_scene_assets.py#ground_lights (authored)", envmap, modified=True)
    dome.CreateTextureFileAttr(Sdf.AssetPath("textures/studio_environment.png"))
    dome.CreateTextureFormatAttr("latlong")
    dome.CreateIntensityAttr(800)
    sun = UsdLux.DistantLight.Define(stage, "/Scene/Lights/Key")
    sun.CreateIntensityAttr(1000)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-35, 25, 30))


def reference(stage, name, usd, pos, quat=None, scale=None):
    prim = UsdGeom.Xform.Define(stage, "/Scene/" + name).GetPrim()
    prim.GetReferences().AddReference(os.path.relpath(usd, directory))
    # Override all source xformOp order so placement is predictable.
    UsdGeom.Xformable(prim).ClearXformOpOrder()
    transform(prim, pos, quat, scale)
    return prim


def static_physics(stage):
    for p in list(stage.TraverseAll()):
        if p.IsA(UsdPhysics.Joint):
            stage.RemovePrim(p.GetPath())
            continue
        for api in (UsdPhysics.RigidBodyAPI, UsdPhysics.ArticulationRootAPI, UsdPhysics.MassAPI):
            if p.HasAPI(api):
                p.RemoveAPI(api)
        for attr in list(p.GetAttributes()):
            if attr.GetName().startswith(("physics:rigidBody", "physics:mass", "physics:centerOfMass",
                                           "physics:diagonalInertia", "physics:principalAxes")):
                p.RemoveProperty(attr.GetName())


def portable_materials(stage):
    """Replace MDL graphs with portable PreviewSurface, retaining their maps."""
    for p in [x for x in stage.Traverse() if x.IsA(UsdShade.Material)]:
        if not p:
            continue
        shader_prims = [x for x in Usd.PrimRange(p) if x.IsA(UsdShade.Shader)]
        if not any(x.HasAttribute("info:mdl:sourceAsset") for x in shader_prims):
            continue
        values = {}
        for source in shader_prims:
            for attr in source.GetAttributes():
                if attr.GetName().startswith("inputs:") and attr.Get() is not None:
                    values[attr.GetName().removeprefix("inputs:")] = attr.Get()
        mat = UsdShade.Material(p)
        for attr in list(p.GetAttributes()):
            if attr.GetName().startswith("outputs:"):
                p.RemoveProperty(attr.GetName())
        for child in list(p.GetChildren()):
            if child.IsA(UsdShade.Shader):
                stage.RemovePrim(child.GetPath())
        path = str(p.GetPath())
        surf = UsdShade.Shader.Define(stage, path + "/Surface")
        surf.CreateIdAttr("UsdPreviewSurface")
        color = values.get("diffuse_color_constant", (0.65, 0.65, 0.65))
        tint = values.get("diffuse_tint", (1.0, 1.0, 1.0))
        color = [float(color[i]) * float(tint[i]) for i in range(3)]
        surf.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        surf.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(values.get("reflection_roughness_constant", .5)))
        surf.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(values.get("metallic_constant", .0)))
        if values.get("specular_level") == 0:
            surf.CreateInput("ior", Sdf.ValueTypeNames.Float).Set(1.0)
        if "glass" in path.lower():
            surf.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(.25)
        surf.CreateOutput("surface", Sdf.ValueTypeNames.Token)
        mat.CreateSurfaceOutput().ConnectToSource(surf.ConnectableAPI(), "surface")
        reader = UsdShade.Shader.Define(stage, path + "/UV")
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)
        maps = [("diffuse_texture", "Albedo", [("diffuseColor", "rgb", Sdf.ValueTypeNames.Color3f)]),
                ("normalmap_texture", "Normal", [("normal", "rgb", Sdf.ValueTypeNames.Normal3f)])]
        if values.get("enable_ORM_texture", False):
            channels = [("occlusion", "r", Sdf.ValueTypeNames.Float)]
            if values.get("reflection_roughness_texture_influence", 1) > 0:
                channels.append(("roughness", "g", Sdf.ValueTypeNames.Float))
            if values.get("metallic_texture_influence", 1) > 0:
                channels.append(("metallic", "b", Sdf.ValueTypeNames.Float))
            maps.append(("ORM_texture", "ORM", channels))
        if values.get("enable_opacity_texture", False):
            maps.append(("opacity_texture", "Opacity", [("opacity", "r", Sdf.ValueTypeNames.Float)]))
            surf.CreateInput("opacityThreshold", Sdf.ValueTypeNames.Float).Set(float(values.get("opacity_threshold", .05)))
        for field, node, channels in maps:
            value = values.get(field)
            if not isinstance(value, Sdf.AssetPath) or not value.path:
                continue
            tex = UsdShade.Shader.Define(stage, path + "/" + node)
            tex.CreateIdAttr("UsdUVTexture")
            tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(value)
            tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB" if node == "Albedo" else "raw")
            tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
            if node == "Albedo":
                brightness = float(values.get("albedo_brightness", 1))
                addition = float(values.get("albedo_add", 0))
                tex.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*(float(x) * brightness for x in tint), 1))
                tex.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*(float(x) * addition for x in tint), 0))
            if node == "Normal":
                tex.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(2, 2, 2, 1))
                tex.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(-1, -1, -1, 0))
            for target, channel, kind in channels:
                tex.CreateOutput(channel, Sdf.ValueTypeNames.Float3 if channel == "rgb" else Sdf.ValueTypeNames.Float)
                surf.CreateInput(target, kind).ConnectToSource(tex.ConnectableAPI(), channel)


def export_portable(stage, output, source):
    static_physics(stage)
    portable_materials(stage)
    flat = stage.Flatten()
    def localize(asset):
        path = Path(asset)
        if path.is_file():
            copied = copy_asset(path)
            return os.path.relpath(copied, output.parent)
        if asset:
            raise FileNotFoundError(f"Unresolved USD dependency: {asset}")
        return asset
    UsdUtils.ModifyAssetPaths(flat, localize)
    flat.Export(str(output))
    record_file(source, output, modified=True)
    return output


def import_usd(src, name, selections=None, prune_far=False):
    src = Path(src)
    layer = Sdf.Layer.FindOrOpen(str(src))
    work = Sdf.Layer.CreateAnonymous()
    if selections is None:
        work.ImportFromString(layer.ExportToString())
    else:
        for path in selections:
            for parent in Sdf.Path(path).GetPrefixes():
                spec = Sdf.CreatePrimInLayer(work, parent)
                spec.specifier = Sdf.SpecifierDef
                spec.typeName = "Xform"
            if not Sdf.CopySpec(layer, path, work, path):
                raise ValueError(f"Cannot extract source USD prim: {path}")
        work.defaultPrim = "World"
    UsdUtils.ModifyAssetPaths(work, lambda asset: str(src.parent / asset)
                             if asset and not Path(asset).is_absolute() and not asset.endswith(".mdl") else asset)
    stage = Usd.Stage.Open(work)
    if prune_far:
        bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy"])
        for p in list(stage.Traverse()):
            if p.IsA(UsdGeom.Mesh):
                bound = bbox.ComputeWorldBound(p).ComputeAlignedRange()
                if not bound.IsEmpty() and (max(abs(x) for x in (*bound.GetMin(), *bound.GetMax())) > 80):
                    stage.RemovePrim(p.GetPath())
        # Original hidden ground plane is replaced by a visible ground below.
        stage.RemovePrim("/Lab/GroundPlane")
    output = directory / (name + ".usd")
    return export_portable(stage, output, src)


def obj_mesh(stage, path, source, mat):
    points, uvs, indices, uv_faces, counts = [], [], [], [], []
    for line in source.read_text().splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "v":
            points.append(tuple(map(float, parts[1:4])))
        elif parts[0] == "vt":
            uvs.append(tuple(map(float, parts[1:3])))
        elif parts[0] == "f":
            counts.append(len(parts) - 1)
            for token in parts[1:]:
                item = token.split("/")
                idx = int(item[0]); indices.append(idx - 1 if idx > 0 else len(points) + idx)
                if len(item) > 1 and item[1]:
                    texidx = int(item[1]); uv_faces.append(uvs[texidx - 1 if texidx > 0 else len(uvs) + texidx])
    if not points or not counts:
        raise ValueError(f"Empty OBJ: {source}")
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray(points))
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateSubdivisionSchemeAttr("none")
    if len(uv_faces) == len(indices):
        UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                              "faceVarying").Set(Vt.Vec2fArray(uv_faces))
    bind(mesh.GetPrim(), mat)
    copy_asset(source, "meshes")
    return mesh.GetPrim()


def convert_mj_object(src, name):
    """Convert just one object XML with mesh UVs, materials and proxy colliders."""
    xml = ET.parse(src).getroot()
    output = directory / (name + ".usd")
    stage = stage_new(output)
    assets = xml.find("asset")
    texfiles = {t.get("name"): copy_asset(src.parent / t.get("file")) for t in assets.findall("texture")}
    mats = {m.get("name"): material(stage, m.get("name"),
            tuple(map(float, m.get("rgba", "0.7 0.7 0.7 1").split())), texfiles.get(m.get("texture")))
            for m in assets.findall("material")}
    fallback = material(stage, "Default")
    meshes = {m.get("name"): src.parent / m.get("file") for m in assets.findall("mesh")}
    serial = 0
    def visit(node, parent):
        nonlocal serial
        for child in node:
            if child.tag == "body":
                serial += 1
                path = parent + "/" + safe_name(child.get("name", f"Body{serial}"))
                p = UsdGeom.Xform.Define(stage, path).GetPrim()
                transform(p, tuple(map(float, child.get("pos", "0 0 0").split())),
                          tuple(map(float, child.get("quat", "1 0 0 0").split())))
                visit(child, path)
            elif child.tag == "geom":
                serial += 1
                path = parent + "/" + safe_name(child.get("name", f"Geometry{serial}"))
                colliding = child.get("class") == "collision"
                if child.get("class") == "spawn":
                    continue
                geom_mat = mats.get(child.get("material"), fallback)
                pos = tuple(map(float, child.get("pos", "0 0 0").split()))
                quat = tuple(map(float, child.get("quat", "1 0 0 0").split()))
                kind = child.get("type", "mesh" if child.get("mesh") else "sphere")
                size = tuple(map(float, child.get("size", "0.02").split()))
                if kind == "mesh":
                    p = obj_mesh(stage, path, meshes[child.get("mesh")], geom_mat)
                    transform(p, pos, quat)
                elif kind == "box":
                    p = box(stage, path, pos, [x * 2 for x in size], geom_mat, collision=colliding)
                    UsdGeom.Xformable(p).AddOrientOp().Set(Gf.Quatf(quat[0], Gf.Vec3f(*quat[1:])))
                elif kind in ("cylinder", "capsule"):
                    geom = (UsdGeom.Cylinder if kind == "cylinder" else UsdGeom.Capsule).Define(stage, path)
                    geom.CreateRadiusAttr(size[0]); geom.CreateHeightAttr(size[1] * 2); geom.CreateAxisAttr("Z")
                    p = geom.GetPrim(); transform(p, pos, quat); bind(p, geom_mat)
                else:
                    geom = UsdGeom.Sphere.Define(stage, path); geom.CreateRadiusAttr(size[0])
                    p = geom.GetPrim(); transform(p, pos, quat); bind(p, geom_mat)
                if colliding:
                    UsdPhysics.CollisionAPI.Apply(p)
                    UsdGeom.Imageable(p).CreateVisibilityAttr("invisible")
    visit(xml.find("worldbody"), "/Scene")
    stage.GetRootLayer().Save()
    record_file(src, output, modified=True)
    return output


def make_d002(refs):
    xmlpath = refs / "lucky/scene.xml"
    xml = ET.parse(xmlpath).getroot()
    stage = stage_new(directory / "scene.usda")
    mats = {m.get("name"): material(stage, m.get("name"), tuple(map(float, m.get("rgba", "0.6 0.6 0.6 1").split())))
            for m in xml.find("asset").findall("material")}
    for body in xml.find("worldbody").findall("body"):
        if body.get("name") not in ("table", "table_white", "red_block"):
            continue
        parent = "/Scene/" + {"table": "SourceTable", "table_white": "TargetTable", "red_block": "Object"}[body.get("name")]
        root = UsdGeom.Xform.Define(stage, parent).GetPrim()
        pos = list(map(float, body.get("pos").split()))
        # XML spawns the dynamic cylinder above the table; author its settled
        # support pose for this static scenery phase instead of leaving it floating.
        if body.get("name") == "red_block":
            pos[2] = 0.713 + 0.020 + 0.035 + 0.002
        transform(root, pos)
        for i, geom in enumerate(body.findall("geom")):
            path = parent + "/" + safe_name(geom.get("name", f"Geom{i}"))
            size = list(map(float, geom.get("size").split()))
            gpos = list(map(float, geom.get("pos", "0 0 0").split()))
            mat = mats.get(geom.get("material")) or material(stage, geom.get("name", f"Mat{i}"),
                                                           tuple(map(float, geom.get("rgba", "0.35 0.2 0.1 1").split())))
            if geom.get("type") == "box":
                box(stage, path, gpos, [v * 2 for v in size], mat)
            else:
                cyl = UsdGeom.Cylinder.Define(stage, path)
                cyl.CreateRadiusAttr(size[0]); cyl.CreateHeightAttr(size[1] * 2); cyl.CreateAxisAttr("Z")
                transform(cyl.GetPrim(), gpos); bind(cyl.GetPrim(), mat); UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    ground_lights(stage, 8)
    stage.GetRootLayer().Save()
    record_file(xmlpath, directory / "scene.usda", modified=True)
    return {"robot_pose": {"position": [-0.60, 0, 0.793], "rotation": [1, 0, 0, 0]},
            "camera": {"eye": [2.1, -2.8, 1.95], "target": [-0.15, -0.3, 0.7]},
            "layout": "XML tables preserved; cylinder rests on the source table; existing Unitree G1 replaces upstream robot."}


def make_d004(refs):
    src = refs / "factory/scenes/humanoid_loading_factory.usd"
    selections = ["/World/Materials", "/World/Factory/Machines/Bank_01_West/Cell_01",
                  "/World/Factory/MaterialRacks/Bank_01_West/Cell_01"]
    cell = import_usd(src, "single_cell", selections)
    stage = stage_new(directory / "scene.usda")
    reference(stage, "FactoryCell", cell, (7.0, 11.0, 0))
    ground_lights(stage, 10)
    yellow = material(stage, "SafetyYellow", (0.95, 0.72, 0.03, 1))
    green = material(stage, "AisleGreen", (0.12, 0.40, 0.28, 1))
    box(stage, "/Scene/Aisle", (2.5, 0, 0.003), (1.2, 7.0, 0.005), green, False)
    for y in (-3.2, 2.4):
        box(stage, "/Scene/WarningLine" + ("South" if y < 0 else "North"), (0, y, 0.005), (4.4, 0.04, 0.006), yellow, False)
    stage.GetRootLayer().Save()
    return {"robot_pose": {"position": [1.18, 0.05, 0.793], "rotation": [0.38268343, 0, 0, -0.92387953]},
            "camera": {"eye": [5.2, 5.2, 3.6], "target": [0.1, -0.4, 0.95]},
            "layout": "One original L-shaped Cell: 2 machines, raw and finished racks, 4 bins and original tubes; no upstream robot or AGV."}


def make_d003(refs):
    nucleus = refs / "nucleus/IsaacLab"
    lab = import_usd(nucleus / "Arena/assets/background_library/galileo_locomanip/galileo_locomanip.usd",
                     "galileo", prune_far=True)
    brown = import_usd(nucleus / "Arena/assets/object_library/brown_box/brown_box.usd", "brown_box")
    blue = import_usd(nucleus / "Mimic/exhaust_pipe_task/exhaust_pipe_assets/blue_sorting_bin.usd", "sorting_bin")
    stage = stage_new(directory / "scene.usda")
    # Retain Arena's planar transform, with floor at Z=0 for the Unitree model.
    reference(stage, "Galileo", lab, (4.420, 1.408, 0))
    # Apply the same +0.795 m vertical adaptation to the original object poses:
    # the box belongs on the middle shelf and the bin on the table.
    reference(stage, "Object", brown, (0.5785, 0.18, 0.0707 + 0.795), (0, 0, 1, 0))
    reference(stage, "SortingBin", blue, (-0.245, -1.6272, -0.2641 + 0.795), (0, 0, 0, 1), (4, 2, 1))
    ground_lights(stage, 18)
    stage.GetRootLayer().Save()
    return {"robot_pose": {"position": [0, 0.18, 0.793], "rotation": [1, 0, 0, 0]},
            "camera": {"eye": [-3.2, -3.5, 2.3], "target": [0.1, -0.6, 0.8]},
            "layout": "Galileo room, shelf, table, shelf-supported box and table-supported blue bin; original relative poses preserved with a common ground-height offset."}


def make_d005(refs):
    nucleus = refs / "nucleus/IsaacLab/Mimic"
    stage = stage_new(directory / "scene.usda")
    sources = [("ExhaustTable", "exhaust_pipe_task/exhaust_pipe_assets/table.usd", (0, 0.65, 0), (1, 1, 1)),
               ("BlueSortingBin", "exhaust_pipe_task/exhaust_pipe_assets/blue_sorting_bin.usd", (0.24, 0.65, 0.76), (1, 1.7, 1)),
               ("BlackSortingBin", "exhaust_pipe_task/exhaust_pipe_assets/black_sorting_bin.usd", (0.50, 0.65, 0.76), (1, 1.7, 1)),
               ("ExhaustPipe", "exhaust_pipe_task/exhaust_pipe_assets/blue_exhaust_pipe.usd", (-0.15, 0.55, 0.759), (.5, .5, 1.5)),
               ("NutWorkbench", "nut_pour_task/nut_pour_assets/table.usd", (-2.25, 0.65, 0), (1, 1, 1)),
               ("Scale", "nut_pour_task/nut_pour_assets/sorting_scale.usd", (-1.98, 0.71, 0.759), (1, 1, 1)),
               ("Bowl", "nut_pour_task/nut_pour_assets/sorting_bowl_yellow.usd", (-2.25, 0.58, 0.759), (1, 1, 1.5)),
               ("Beaker", "nut_pour_task/nut_pour_assets/sorting_beaker_red.usd", (-2.48, 0.65, 0.759), (.45, .45, 1.3)),
               ("NutBin", "nut_pour_task/nut_pour_assets/sorting_bin_blue.usd", (-2.80, 0.65, 0.759), (.75, 1, 1)),
               ("Nut", "nut_pour_task/nut_pour_assets/factory_m16_nut_green.usd", (-2.48, 0.65, 0.774), (.5, .5, .5))]
    for name, rel, pos, scale in sources:
        asset = import_usd(nucleus / rel, name.lower())
        reference(stage, name, asset, pos, scale=scale)
    ground_lights(stage, 10)
    stage.GetRootLayer().Save()
    return {"robot_pose": {"position": [0, -0.20, 0.793], "rotation": [0.70710678, 0, 0, 0.70710678]},
            "camera": {"eye": [2.4, -3.7, 2.6], "target": [-1.1, 0.55, 0.8]},
            "layout": "Original exhaust-sorting workbench plus adjacent nut-pouring workbench; table heights adapted to G1, props grounded on support surfaces."}


def make_d001(refs):
    assets = refs / "hmg/humanoidmimicgen/locomanipulation/models/assets/objects/omniverse/locomanip"
    table = convert_mj_object(assets / "factory_ergo_table/model.xml", "industrial_table")
    shelf = convert_mj_object(assets / "shelf_a12/model.xml", "shelf")
    drill = convert_mj_object(assets / "powerdrill_b01/model.xml", "drill")
    holder = convert_mj_object(assets / "powerdrill_holder/model.xml", "drill_holder")
    stage = stage_new(directory / "scene.usda")
    reference(stage, "SourceTable", table, (1.2, 0, 0), (0, 0, 0, 1))
    reference(stage, "TargetTable", table, (0, 1.2, 0), (math.sqrt(.5), 0, 0, -math.sqrt(.5)))
    reference(stage, "Shelf", shelf, (2.5, 1.6, 0))
    reference(stage, "Drill", drill, (0.94, 0, 0.80))
    reference(stage, "DrillHolder", holder, (2.5, 1.6, 0.91))
    steel = material(stage, "ObstacleSteel", (.25, .30, .35, 1), metallic=.6)
    cardboard = material(stage, "BoxCardboard", (.56, .38, .19, 1))
    box(stage, "/Scene/IndustrialBox", (1.4, 0.4, .94), (.28, .25, .28), cardboard)
    box(stage, "/Scene/Obstacle", (-1.3, 1.5, .3), (.6, .4, .6), steel)
    ground_lights(stage, 10)
    stage.GetRootLayer().Save()
    return {"robot_pose": {"position": [0, 0, 0.793], "rotation": [1, 0, 0, 0]},
            "camera": {"eye": [-3.4, -3.8, 2.5], "target": [0.8, 0.75, 0.9]},
            "layout": "HMG LMDrillPnP90 table layout, converted textured industrial tables/shelf/drill/holder; authored box and obstacle."}


def main():
    global directory, manifest
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference-root", type=Path, default=Path.home() / "unitree_demo_upstreams")
    parser.add_argument("--design-id", action="append", choices=list(SOURCES))
    args = parser.parse_args()
    refs = args.reference_root.resolve()
    registry_file = ROOT / "configs/scene_registry.yaml"
    registry = json.loads(registry_file.read_text()) if registry_file.exists() else {}
    builders = {"D002": make_d002, "D004": make_d004, "D003": make_d003, "D005": make_d005, "D001": make_d001}
    for design in args.design_id or builders:
        dirname, name, repo, checkout = SOURCES[design]
        directory = OUT / dirname
        directory.mkdir(parents=True, exist_ok=True)
        manifest = []
        layout = builders[design](refs)
        scene_path = directory / "scene.usda"
        if not any(x["imported_file"] == str(scene_path.relative_to(ROOT)) for x in manifest):
            record_file(f"{refs / checkout} (layout reconstructed from source assets/configuration)",
                        scene_path, modified=True)
        for notice in ("LICENSE", "LICENCE", "LICENSE.md", "NOTICE", "THIRD_PARTY_NOTICES.md"):
            src = refs / checkout / notice
            if src.is_file():
                dst = directory / "licenses" / notice
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(src, dst); record_file(src, dst)
        if design == "D001":
            src = refs / "hmg/LICENSES/ROBOCASA-MIT.txt"
            dst = directory / "licenses/ROBOCASA-MIT.txt"
            shutil.copy2(src, dst); record_file(src, dst)
        commit = subprocess.check_output(["git", "-C", str(refs / checkout), "rev-parse", "HEAD"], text=True).strip()
        # Quarantine only obsolete hash-named files generated by this importer.
        # Original project assets and source checkouts are never touched.
        current_files = {ROOT / x["imported_file"] for x in manifest}
        for subdir in ("textures", "meshes"):
            for old in (directory / subdir).glob("*"):
                if old.is_file() and re.search(r"_[0-9a-f]{10}$", old.stem) and old not in current_files:
                    backup = Path("/tmp/humanoid_scene_refs/pruned_scene_assets") / dirname / subdir / old.name
                    backup.parent.mkdir(parents=True, exist_ok=True)
                    shutil.move(old, backup)
        (directory / "manifest.json").write_text(json.dumps({"design_id": design, "source": "https://github.com/" + repo,
            "source_commit": commit, "files": manifest, "scope": "scene assets only", "layout": layout["layout"]}, indent=2) + "\n")
        assets = sorted(str(p.relative_to(ROOT)) for p in directory.rglob("*") if p.is_file()
                        and p.suffix.lower() in {".usd", ".usda", ".usdc", ".obj", ".png", ".jpg", ".jpeg"})
        registry[design] = {"name": name, "source": "https://github.com/" + repo, "source_commit": commit,
                            "robot": "g129", "scene": str((directory / "scene.usda").relative_to(ROOT)),
                            "imported_assets": assets, "status": "loadable", **layout}
        registry_file.parent.mkdir(parents=True, exist_ok=True)
        registry_file.write_text(json.dumps(dict(sorted(registry.items())), indent=2) + "\n")
        print(f"IMPORTED {design} assets={len(assets)} {layout['layout']}", flush=True)


if __name__ == "__main__":
    main()
