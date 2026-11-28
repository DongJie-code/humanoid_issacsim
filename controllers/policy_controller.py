"""Explicit compatibility record for imported policies.

The bundled gait model is 910 inputs -> 12 outputs. Lucky Robots' walker is
99 -> 29 and its reacher is 36 -> 7; those models are reference_only here.
"""
from controllers.gait_policy import WalkingPolicy


class GaitPolicyAdapter:
    """The Unitree 910→12 model behind a replaceable action interface."""

    def __init__(self, robot, model_path):
        self.policy = WalkingPolicy(robot, model_path)

    def apply(self, joint_targets, base_command):
        return self.policy.apply(joint_targets, base_command)


POLICY_COMPATIBILITY = {
    'unitree_bundled_gait': 'compatible',
    'luckyrobots_walker': 'reference_only',
    'luckyrobots_reacher': 'reference_only',
    'humanoidmimicgen_wbc': 'reference_only',
    'isaaclab_arena_g1_wbc_pink': 'needs_adapter',
}
