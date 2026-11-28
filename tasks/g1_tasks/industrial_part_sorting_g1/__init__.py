"""Register the D005 Unitree G1 scenario with Gymnasium."""
import gymnasium as gym
from tasks.g1_tasks.demo_env_cfg import IndustrialSortingEnvCfg

gym.register(
    id='Isaac-G1-IndustrialPartSorting-G129-Dex1-Wholebody',
    entry_point='isaaclab.envs:ManagerBasedRLEnv',
    kwargs={'env_cfg_entry_point': IndustrialSortingEnvCfg},
    disable_env_checker=True,
)
