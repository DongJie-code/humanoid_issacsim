"""Real Isaac Lab scene/reset/step/camera smoke check for one Design ID.

Run with the Isaac Lab environment: python tests/smoke_designs.py --design-id D006
"""
import argparse
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ['PROJECT_ROOT'] = str(ROOT)

parser = argparse.ArgumentParser()
parser.add_argument('--design-id', required=True, choices=[f'D{i:03}' for i in range(2,7)])
parser.add_argument('--device', default='cpu')
parser.add_argument('--enable_cameras', action='store_true')
parser.add_argument('--screenshot-dir', type=Path,
                    help='Save one RGB frame from the robot front camera for visual inspection.')
args = parser.parse_args()
if args.screenshot_dir and not args.enable_cameras:
    parser.error('--screenshot-dir requires --enable_cameras')

from isaaclab.app import AppLauncher
launcher = AppLauncher(headless=True, device=args.device, enable_cameras=args.enable_cameras)
app = launcher.app
try:
    import gymnasium as gym
    import omni.usd
    import torch
    import tasks  # registers Unitree Gym tasks
    from scenarios.registry import get_design
    from isaaclab_tasks.utils.parse_cfg import parse_env_cfg

    row = get_design(args.design_id)
    cfg = parse_env_cfg(row['task_id'], device=args.device, num_envs=1)
    cfg.seed = 42
    if not args.enable_cameras:
        for name in ('front_camera','left_wrist_camera','right_wrist_camera'):
            setattr(cfg.scene,name,None)
    env = gym.make(row['task_id'], cfg=cfg).unwrapped
    try:
        env.reset()
        robot=env.scene['robot']
        obj=env.scene['object']
        assert robot.data.joint_pos.shape[0]==1 and obj.data.root_pos_w.shape==(1,3)
        for _ in range(5):
            result=env.step(torch.zeros((1,env.action_manager.total_action_dim),device=args.device))
        assert result is not None
        source_prims = {
            'D003': '/World/envs/env_0/Object/arena_box',
            'D004': '/World/envs/env_0/Object/source_drill',
            'D005': '/World/envs/env_0/Object/source_exhaust_pipe',
            'D006': '/World/envs/env_0/Object/source_workpiece',
        }
        if args.design_id in source_prims:
            assert omni.usd.get_context().get_stage().GetPrimAtPath(source_prims[args.design_id]).IsValid()
        if args.design_id=='D006':
            assert 'finished_table' in env.scene.keys()
            assert 'press_head' in env.scene.keys()
        if args.enable_cameras:
            env.sim.render()
            image=env.scene['front_camera'].data.output['rgb']
            assert image is not None and image.shape[0]==1
            print('CAMERA',tuple(image.shape),flush=True)
            if args.screenshot_dir:
                import cv2
                args.screenshot_dir.mkdir(parents=True, exist_ok=True)
                path = args.screenshot_dir / f'{args.design_id}_front.png'
                frame = image[0, ..., :3].detach().cpu().numpy()
                assert cv2.imwrite(str(path), cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
                print('SCREENSHOT',path,flush=True)
        print('PASS',args.design_id,row['task_id'],'robot',robot.data.root_pos_w[0].tolist(),
              'object',obj.data.root_pos_w[0].tolist(),flush=True)
    finally:
        env.close()
finally:
    app.close()
