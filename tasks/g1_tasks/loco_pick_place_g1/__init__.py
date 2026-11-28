"""Register the D003 Unitree G1 scenario with Gymnasium."""
import gymnasium as gym
from tasks.g1_tasks.demo_env_cfg import LocoPickPlaceEnvCfg

gym.register(
    id='Isaac-G1-LocoPickPlace-G129-Dex1-Wholebody',
    entry_point='isaaclab.envs:ManagerBasedRLEnv',
    kwargs={'env_cfg_entry_point': LocoPickPlaceEnvCfg},
    disable_env_checker=True,
)
