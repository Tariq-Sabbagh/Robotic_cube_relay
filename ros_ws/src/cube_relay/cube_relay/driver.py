"""Webots calls init once and step once per simulation tick."""

import json
import os

import rclpy
from std_msgs.msg import String

from .arm_trial import ArmTrial
from .bonus import BonusRelay
from .devices import YouBotDevices
from .motion_trial import MotionTrial
from .relay import Relay
from .vision_trial import VisionTrial


class RelayDriver:
    def init(self, webots_node, properties):
        self.start(webots_node.robot, os.getenv("CUBE_RELAY_STAGE"), os.getenv("CUBE_RELAY_CARGO", "plate"))

    def start(self, robot, stage, cargo="plate"):
        self.robot = robot
        self.devices = YouBotDevices(self.robot)
        self.next_report = 0.0
        self.reported = False
        if not rclpy.ok():
            rclpy.init()
        name = self.robot.getName()
        self.node = rclpy.create_node(f"{name}_relay")
        self.report = self.node.create_publisher(String, f"/cube_relay/{name}/devices", 1)
        self.stage = stage
        self.trial = None
        if self.stage == "motion":
            self.trial = MotionTrial(self.devices)
        elif self.stage == "arm" and name == "robot_1":
            self.trial = ArmTrial(self.devices)
        elif self.stage == "vision" and name == "robot_1":
            self.trial = VisionTrial(self.devices)
        elif self.stage in ("one", "relay"):
            role = 1 if name == "robot_1" else 2
            self.trial = Relay(self.devices, self.node, role, 1 if self.stage == "one" else 4)
        elif self.stage == "bonus":
            role = 1 if name == "robot_1" else 2
            self.trial = BonusRelay(self.devices, self.node, role, cargo)
        self.trial_reported = False

    def stop(self):
        self.node.destroy_node()

    def step(self):
        if not self.devices.ready():
            return
        now = self.robot.getTime()
        if self.trial:
            if self.stage in ("one", "relay", "bonus"):
                rclpy.spin_once(self.node, timeout_sec=0)
            self.trial.step(now)
            if self.trial.result and not self.trial_reported:
                self.node.get_logger().info(f"{self.stage.upper()} {self.robot.getName()} {self.trial.result}")
                self.trial_reported = True
        if now < self.next_report:
            return
        wheels, arm, fingers = self.devices.read_positions()
        payload = {"robot": self.robot.getName(), "wheels": len(wheels), "arm": len(arm), "fingers": len(fingers)}
        self.report.publish(String(data=json.dumps(payload)))
        self.next_report = now + 0.5
        if not self.reported:
            self.node.get_logger().info(f"DEVICES_OK {payload}")
            self.reported = True
