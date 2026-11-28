"""Scene geometry, objects and sensors for the G1 transport scenarios."""
from pathlib import Path
import math

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg
from isaaclab.sensors import CameraCfg, ContactSensorCfg

from scenarios.registry import ROOT


def spawn_transport_table(prim_path, cfg, translation=None, orientation=None, **kwargs):
    """Use the asset's actual mesh surfaces for both support and lidar returns."""
    from pxr import Usd, UsdPhysics
    root = sim_utils.spawn_from_usd(prim_path, cfg, translation, orientation, **kwargs)
    # Referenced geometry is instanced; author overrides only in this scene.
    while True:
        instances = [p for p in Usd.PrimRange(root) if p.IsInstance()]
        if not instances:
            break
        for prim in instances:
            prim.SetInstanceable(False)
    for prim in Usd.PrimRange(root):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
        if prim.GetTypeName() == 'Mesh':
            UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(True)
            UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr('none')
    return root


def spawn_reference_visual(prim_path, cfg, translation=None, orientation=None, **kwargs):
    """Show source geometry while leaving the tested task physics in place."""
    from pxr import Usd, UsdPhysics
    root = sim_utils.spawn_from_usd(prim_path, cfg, translation, orientation, **kwargs)
    for prim in Usd.PrimRange(root):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            prim.RemoveAPI(UsdPhysics.RigidBodyAPI)
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            prim.RemoveAPI(UsdPhysics.CollisionAPI)
    return root


def configure_transport_scene(cfg, args):
    scene = cfg.scene
    design_id = getattr(args, 'design_id', None)
    scene.room_walls = None
    scene.packing_table1 = None
    scene.packing_table2 = None
    scene.world_camera = None
    scene.robot_camera = None
    scene.robot.init_state.pos = (-0.60, 0.0, 0.80)
    scene.robot.init_state.rot = (1.0, 0.0, 0.0, 0.0)
    # Continuously controlled articulations must not enter PhysX sleep while
    # waiting at a waypoint; target updates alone may not wake a sleeping island.
    scene.robot.spawn.articulation_props.sleep_threshold = 0.0
    scene.robot.spawn.rigid_props.sleep_threshold = 0.0
    scene.object.spawn.rigid_props.sleep_threshold = 0.0
    # Preserve the policy's default posture, including observation offsets.
    for key in ("shoulders", "arms", "wrist"):
        scene.robot.actuators[key].stiffness = 120.0 if key != "wrist" else 60.0
        scene.robot.actuators[key].damping = 8.0
    scene.robot.actuators["hands"].friction = 0.5
    scene.robot.actuators["hands"].stiffness = 1000.0
    scene.robot.actuators["hands"].damping = 20.0
    scene.ground = AssetBaseCfg(
        prim_path="/World/GroundPlane", collision_group=-1,
        spawn=sim_utils.GroundPlaneCfg(size=(12.0, 12.0), color=(0.19, 0.22, 0.27)),
    )
    table_path = ROOT / 'assets/environments/PackingTable_2/PackingTable.usd'
    for name, y in (("source_table", 0.18),
                    ("destination_table", 0.18 - args.transport_distance)):
        setattr(scene, name, AssetBaseCfg(
            prim_path=f"{{ENV_REGEX_NS}}/{name}",
            init_state=AssetBaseCfg.InitialStateCfg(pos=(0.85, y, 0.0),
                                                   rot=(math.sqrt(0.5), 0, 0, math.sqrt(0.5))),
            spawn=sim_utils.UsdFileCfg(usd_path=str(table_path), func=spawn_transport_table,
                scale=(0.40, 0.70 / 0.762, 0.72 / 0.9940513388652052)),
        ))
    def fixture(name, pos, size, color):
        setattr(scene, name, AssetBaseCfg(
            prim_path=f'{{ENV_REGEX_NS}}/{name}',
            init_state=AssetBaseCfg.InitialStateCfg(pos=pos),
            spawn=sim_utils.CuboidCfg(size=size,
                collision_props=sim_utils.CollisionPropertiesCfg(),
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=color))))

    asset_root = ROOT / 'assets'
    def reference_visual(name, relative, pos, scale=(1.0, 1.0, 1.0), follow_object=False):
        path = asset_root / relative
        if not path.is_file():
            raise FileNotFoundError(
                f'{design_id} requires {path}. Run python3 tools/fetch_reference_assets.py '
                'and python3 tools/build_reference_usd.py first.')
        setattr(scene, name, AssetBaseCfg(
            prim_path=(f'{{ENV_REGEX_NS}}/Object/{name}' if follow_object else
                       f'{{ENV_REGEX_NS}}/{name}'),
            init_state=AssetBaseCfg.InitialStateCfg(pos=pos),
            spawn=sim_utils.UsdFileCfg(usd_path=str(path), scale=scale,
                                       func=spawn_reference_visual)))

    if design_id == 'D003':
        reference_visual('arena_box', 'external/arena/brown_box/brown_box.usd',
                         (0.0, 0.0, 0.0), (.35, .35, 1.75), follow_object=True)
        reference_visual('arena_bin',
                         'external/nucleus/Mimic/exhaust_pipe_task/exhaust_pipe_assets/blue_sorting_bin.usd',
                         (.65, .18 - args.transport_distance, .73))

    if design_id == 'D006':
        finished_y = 0.18 - 2 * args.transport_distance
        scene.finished_table = AssetBaseCfg(
            prim_path='{ENV_REGEX_NS}/finished_table',
            init_state=AssetBaseCfg.InitialStateCfg(pos=(0.85, finished_y, 0.0),
                rot=(math.sqrt(0.5), 0, 0, math.sqrt(0.5))),
            spawn=sim_utils.UsdFileCfg(usd_path=str(table_path), func=spawn_transport_table,
                scale=(0.40, 0.70 / 0.762, 0.72 / 0.9940513388652052)))
        # Original geometry for one press cell; the clear center remains reachable.
        machine_y = 0.18 - args.transport_distance
        fixture('press_column', (1.35, machine_y, 0.85), (.16, .45, 1.70), (.80, .62, .05))
        fixture('press_head', (1.11, machine_y, 1.59), (.50, .45, .15), (.80, .62, .05))
        # Low bin rims show the input/output stations without covering the grip point.
        fixture('raw_bin_rim', (1.18, 0.18, .775), (.055, .55, .11), (.20, .43, .68))
        fixture('finished_bin_rim', (1.18, finished_y, .775), (.055, .55, .11), (.18, .58, .39))
        reference_visual('source_lathe', 'scenario_props/lathe.usda', (2.05, machine_y, .40), (.70, .70, .70))
        reference_visual('source_raw_bin', 'scenario_props/factory_bin.usda', (1.43, .18, .72))
        reference_visual('source_finished_bin', 'scenario_props/factory_bin.usda', (1.43, finished_y, .72))
        reference_visual('source_workpiece', 'scenario_props/aluminum_tube_workpiece.usda',
                         (0.0, 0.0, 0.0), follow_object=True)
    elif design_id == 'D004':
        reference_visual('source_drill', 'scenario_props/powerdrill.usda', (0.0, 0.0, 0.0),
                         follow_object=True)
        reference_visual('tool_holder', 'scenario_props/powerdrill_holder.usda',
                         (1.43, .18, .72), (.55, .55, .55))
    elif design_id == 'D005':
        reference_visual('source_exhaust_pipe',
                         'external/nucleus/Mimic/exhaust_pipe_task/exhaust_pipe_assets/blue_exhaust_pipe.usd',
                         (0.0, 0.0, -.175), follow_object=True)
        reference_visual('source_sorting_bin',
                         'external/nucleus/Mimic/exhaust_pipe_task/exhaust_pipe_assets/blue_sorting_bin.usd',
                         (.65, .18 - args.transport_distance, .73), (1.8, 1.4, 1.0))
        reference_visual('source_task_table',
                         'external/nucleus/Mimic/exhaust_pipe_task/exhaust_pipe_assets/table.usd',
                         (2.30, .18 - args.transport_distance, 0.0), (.65, .65, .95))
    if design_id == 'D004':
        # A simple upright industrial tool: the grip shaft remains the actual collider.
        scene.object.spawn.radius = .018
        scene.object.spawn.visual_material = sim_utils.PreviewSurfaceCfg(diffuse_color=(.28, .31, .35))
    elif design_id == 'D005':
        # Simplified pipe blank; no foreign mesh or unlicensed industrial asset.
        scene.object.spawn.radius = .018
        scene.object.spawn.visual_material = sim_utils.PreviewSurfaceCfg(diffuse_color=(.12, .32, .75))
    scene.object.init_state.pos = (0.65, 0.18, 0.896)
    scene.object.init_state.rot = (1.0, 0.0, 0.0, 0.0)
    scene.object.spawn.mass_props.mass = 0.15
    scene.object.spawn.visual_material = sim_utils.PreviewSurfaceCfg(diffuse_color=(0.95, 0.55, 0.08))
    scene.object.spawn.rigid_props.linear_damping = 0.2
    scene.object.spawn.rigid_props.angular_damping = 0.5
    if design_id == 'D004':
        scene.object.spawn.visual_material = sim_utils.PreviewSurfaceCfg(diffuse_color=(.28, .31, .35), opacity=0.0)
    elif design_id == 'D005':
        scene.object.spawn.visual_material = sim_utils.PreviewSurfaceCfg(diffuse_color=(.12, .32, .75), opacity=0.0)
    elif design_id == 'D003':
        scene.object.spawn.visual_material = sim_utils.PreviewSurfaceCfg(diffuse_color=(.58, .38, .22), opacity=0.0)
    elif design_id == 'D006':
        scene.object.spawn.visual_material = sim_utils.PreviewSurfaceCfg(diffuse_color=(.72, .74, .76), opacity=0.0)
    elif design_id == 'D002':
        import xml.etree.ElementTree as ET
        source_xml = asset_root / 'external/luckyrobots/scene.xml'
        if not source_xml.is_file():
            raise FileNotFoundError(f'{source_xml}; run python3 tools/fetch_reference_assets.py')
        rgba = ET.parse(source_xml).find(".//material[@name='red_plastic']").attrib['rgba']
        scene.object.spawn.visual_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=tuple(float(value) for value in rgba.split()[:3]))
    for finger in (1, 2):
        for segment in (1, 2, 3):
            setattr(scene, f"left_finger_{finger}_{segment}_contact", ContactSensorCfg(
                prim_path=f"{{ENV_REGEX_NS}}/Robot/left_hand_Link{finger}_{segment}",
                update_period=0.0, history_length=3,
                filter_prim_paths_expr=["{ENV_REGEX_NS}/Object"],
            ))
    # This runner owns observation sampling; it does not create DDS publishers.
    for name in ("robot_joint_state", "robot_gipper_state", "camera_image"):
        setattr(cfg.observations.policy, name, None)
    for name in ("front_camera", "left_wrist_camera", "right_wrist_camera"):
        camera = getattr(scene, name)
        if not args.enable_cameras:
            setattr(scene, name, None)
        else:
            camera.width, camera.height, camera.update_period = 320, 240, 0.1
    cfg.sim.dt = 0.005
    if args.record_dir:
        scene.recording_camera = CameraCfg(
            prim_path='/World/TransportRecordingCamera', width=1280, height=720,
            update_period=0.1, data_types=['rgb'],
            spawn=sim_utils.PinholeCameraCfg(focal_length=24, horizontal_aperture=30,
                                           clipping_range=(0.1, 100.0)))
    cfg.sim.enable_scene_query_support = True
    cfg.sim.render_interval = 4
    cfg.decimation = 4
