"""Webots calls init once and step once per simulation tick."""

import json
import os

import rclpy
from std_msgs.msg import String

from .devices import YouBotDevices
from .motion_trial import MotionTrial


class RelayDriver:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        self.devices = YouBotDevices(self.robot)
        self.next_report = 0.0
        self.reported = False
        if not rclpy.ok():
            rclpy.init()
        name = self.robot.getName()
        self.node = rclpy.create_node(f"{name}_relay")
        self.report = self.node.create_publisher(String, f"/cube_relay/{name}/devices", 1)
        self.trial = MotionTrial(self.devices) if os.getenv("CUBE_RELAY_STAGE") == "motion" else None
        self.trial_reported = False

    def step(self):
        if not self.devices.ready():
            return
        now = self.robot.getTime()
        if self.trial:
            self.trial.step(now)
            if self.trial.result and not self.trial_reported:
                self.node.get_logger().info(f"MOTION {self.robot.getName()} {self.trial.result}")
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
