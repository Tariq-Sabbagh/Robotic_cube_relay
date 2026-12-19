"""Webots calls init once and step once per simulation tick."""

import json

import rclpy
from std_msgs.msg import String

from .devices import YouBotDevices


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

    def step(self):
        if not self.devices.ready() or self.robot.getTime() < self.next_report:
            return
        wheels, arm, fingers = self.devices.read_positions()
        payload = {"robot": self.robot.getName(), "wheels": len(wheels), "arm": len(arm), "fingers": len(fingers)}
        self.report.publish(String(data=json.dumps(payload)))
        self.next_report = self.robot.getTime() + 0.5
        if not self.reported:
            self.node.get_logger().info(f"DEVICES_OK {payload}")
            self.reported = True
