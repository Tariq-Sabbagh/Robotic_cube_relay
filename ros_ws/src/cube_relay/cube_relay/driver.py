"""Choose the controller for a stage and connect it to the Webots ROS driver."""

import os

from .arm_trial import ArmTrial
from .bonus import BonusController
from .motion_trial import MotionTrial
from .relay import RelayController
from .robot_controller import RobotController
from .vision_trial import VisionTrial


def create_controller(stage, cargo="plate", name="robot_1"):
    if stage in ("one", "relay"):
        return RelayController(stage)
    if stage == "bonus":
        return BonusController(stage, cargo)
    if stage == "motion":
        return MotionTrial(stage)
    if stage == "arm" and name == "robot_1":
        return ArmTrial(stage)
    if stage == "vision" and name == "robot_1":
        return VisionTrial(stage)
    return RobotController(stage)


class RelayDriver:
    # the ROS driver calls init once, then step on every simulation step
    def init(self, webots_node, properties):
        stage = os.getenv("CUBE_RELAY_STAGE", "devices")
        cargo = os.getenv("CUBE_RELAY_CARGO", "plate")
        self.robot = create_controller(stage, cargo, webots_node.robot.getName())

    def step(self):
        self.robot.control_step()

    def stop(self):
        self.robot.close()
