"""Scenario configs built on the existing Unitree G1 Wholebody Isaac Lab task."""
import torch
from isaaclab.managers import RewardTermCfg as RewTerm, TerminationTermCfg as DoneTerm
from isaaclab.utils import configclass
from tasks.g1_tasks.move_cylinder_g1_29dof_dex1_wholebody.move_cylinder_g1_29dof_dex1_hw_env_cfg import MoveCylinderG129Dex1WholebodyEnvCfg


def goal_reward(env):
    target = getattr(env.cfg, 'demo_target', (0.65, -1.02, 0.896))
    distance = torch.linalg.vector_norm(env.scene['object'].data.root_pos_w -
                                        torch.tensor(target, device=env.device), dim=-1)
    return torch.exp(-4.0 * distance)


def goal_success(env):
    target = getattr(env.cfg, 'demo_target', (0.65, -1.02, 0.896))
    object_data = env.scene['object'].data
    distance = torch.linalg.vector_norm(object_data.root_pos_w -
                                        torch.tensor(target, device=env.device), dim=-1)
    speed = torch.linalg.vector_norm(object_data.root_lin_vel_w, dim=-1)
    return (distance < .15) & (speed < .10)


def lost_object(env):
    return env.scene['object'].data.root_pos_w[:, 2] < .35


@configclass
class DemoRewardsCfg:
    progress = RewTerm(func=goal_reward, weight=1.0)


@configclass
class DemoTerminationsCfg:
    success = DoneTerm(func=goal_success)
    failure = DoneTerm(func=lost_object)


class _ScenarioCfg(MoveCylinderG129Dex1WholebodyEnvCfg):
    DESIGN_ID = None

    def __post_init__(self):
        super().__post_init__()
        from types import SimpleNamespace
        from scenarios.transport.scene import configure_transport_scene
        configure_transport_scene(self, SimpleNamespace(
            design_id=self.DESIGN_ID, transport_distance=1.2,
            enable_cameras=True, record_dir=None))
        self.demo_target = (0.65, -2.22 if self.DESIGN_ID == 'D006' else -1.02, 0.896)
        self.episode_length_s = 240.0


@configclass
class TablePickPlaceEnvCfg(_ScenarioCfg):
    DESIGN_ID = 'D002'
    rewards: DemoRewardsCfg = DemoRewardsCfg()
    terminations: DemoTerminationsCfg = DemoTerminationsCfg()


@configclass
class LocoPickPlaceEnvCfg(_ScenarioCfg):
    DESIGN_ID = 'D003'
    rewards: DemoRewardsCfg = DemoRewardsCfg()
    terminations: DemoTerminationsCfg = DemoTerminationsCfg()


@configclass
class IndustrialDrillEnvCfg(_ScenarioCfg):
    DESIGN_ID = 'D004'
    rewards: DemoRewardsCfg = DemoRewardsCfg()
    terminations: DemoTerminationsCfg = DemoTerminationsCfg()


@configclass
class IndustrialSortingEnvCfg(_ScenarioCfg):
    DESIGN_ID = 'D005'
    rewards: DemoRewardsCfg = DemoRewardsCfg()
    terminations: DemoTerminationsCfg = DemoTerminationsCfg()


@configclass
class MachineLoadingEnvCfg(_ScenarioCfg):
    DESIGN_ID = 'D006'
    rewards: DemoRewardsCfg = DemoRewardsCfg()
    terminations: DemoTerminationsCfg = DemoTerminationsCfg()
