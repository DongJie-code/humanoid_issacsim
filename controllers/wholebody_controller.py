"""Adapter from task state commands to the tested Unitree walking/IK runner."""
from controllers.base_controller import BaseController


class ScriptedWholebodyController(BaseController):
    def __init__(self, transport):
        self.transport = transport

    def navigate(self, target, phase):
        return self.transport.walk_to(target, phase, .30)

    def reach(self, target, phase='REACH'):
        return self.transport.reach(target, phase)

    def grasp(self):
        return self.transport.grasp()

    def release(self):
        self.transport.release_object()
        self.transport.gripper_target = self.transport.open_gripper
        self.transport.hold('open gripper', .8)

    def stand(self, seconds):
        return self.transport.stand(seconds)
