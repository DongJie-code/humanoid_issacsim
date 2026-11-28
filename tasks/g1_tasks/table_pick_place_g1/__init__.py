"""Register the D002 Unitree G1 scenario with Gymnasium."""
import gymnasium as gym
from tasks.g1_tasks.demo_env_cfg import TablePickPlaceEnvCfg

gym.register(
    id='Isaac-G1-TablePickPlace-G129-Dex1-Wholebody',
    entry_point='isaaclab.envs:ManagerBasedRLEnv',
    kwargs={'env_cfg_entry_point': TablePickPlaceEnvCfg},
    disable_env_checker=True,
)
