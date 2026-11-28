"""Register the D004 Unitree G1 scenario with Gymnasium."""
import gymnasium as gym
from tasks.g1_tasks.demo_env_cfg import IndustrialDrillEnvCfg

gym.register(
    id='Isaac-G1-DrillPickPlace-G129-Dex1-Wholebody',
    entry_point='isaaclab.envs:ManagerBasedRLEnv',
    kwargs={'env_cfg_entry_point': IndustrialDrillEnvCfg},
    disable_env_checker=True,
)
