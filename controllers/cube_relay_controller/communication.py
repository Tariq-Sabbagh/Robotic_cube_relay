"""ROS 2 nodes, topics and message validation."""

import json
import re

import rclpy
from std_msgs.msg import String

from arena import CUBE_COLORS


PHASES = {
    "start", "ready", "offered", "accepted", "far_dock",
    "presented", "received", "clear", "complete", "fault",
    "pair_offered", "pair_accepted", "pair_far_dock", "pair_presented", "pair_received",
}


def read_status(raw):
    try:
        status = json.loads(raw)
        run, index, color, phase = (status[key] for key in ("run", "index", "color", "phase"))
    except (ValueError, KeyError, TypeError):
        return None
    if not isinstance(run, str) or not re.fullmatch(r"[a-f0-9]{32}", run):
        return None
    if type(index) is not int or not 0 <= index <= 4:
        return None
    if not isinstance(color, str) or color not in (*CUBE_COLORS, ""):
        return None
    if not isinstance(phase, str) or phase not in PHASES:
        return None
    return status


class Radio:
    def __init__(self, name, role):
        rclpy.init(args=[])
        self.node = rclpy.create_node(f"{name}_relay")
        self.log = self.node.get_logger().info
        self.role = role
        self.latest = None
        self.last_sent = None
        self.next_send = 0.0
        self.next_devices = 0.0
        self.devices = self.node.create_publisher(String, f"/cube_relay/{name}/devices", 1)
        self.publisher = self.node.create_publisher(String, f"/cube_relay/robot{role}/status", 10)
        self.subscription = self.node.create_subscription(
            String, f"/cube_relay/robot{3 - role}/status", self.receive, 10
        )

    def poll(self):
        rclpy.spin_once(self.node, timeout_sec=0)

    def report_devices(self, counts, now):
        if now >= self.next_devices:
            if self.next_devices == 0.0:
                self.log(f"DEVICES_OK {counts}")
            self.devices.publish(String(data=json.dumps(counts)))
            self.next_devices = now + 0.5

    def close(self):
        self.node.destroy_node()
        rclpy.try_shutdown()

    def receive(self, message):
        status = read_status(message.data)
        if status is not None:
            self.latest = status

    def matches(self, run, index, phase, color=None):
        status = self.latest
        return bool(
            status and status["run"] == run and status["index"] == index
            and status["phase"] == phase and (color is None or status["color"] == color)
        )

    def send(self, run, index, color, phase, now):
        current = (run, index, color, phase)
        if current != self.last_sent or now >= self.next_send:
            payload = {"run": run, "index": index, "color": color, "phase": phase}
            self.publisher.publish(String(data=json.dumps(payload)))
            self.next_send = now + 0.28
            self.last_sent = current
