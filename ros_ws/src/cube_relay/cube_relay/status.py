"""The two topic messages carry only run, cube index, color, and phase."""

import json
import re

from std_msgs.msg import String

from .arena import CUBE_COLORS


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


class RelayStatus:
    def __init__(self, node, role):
        self.latest = None
        self.last_sent = None
        self.next_send = 0.0
        self.publisher = node.create_publisher(String, f"/cube_relay/robot{role}/status", 10)
        self.subscription = node.create_subscription(
            String, f"/cube_relay/robot{3 - role}/status", self.receive, 10
        )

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
            payload = dict(zip(("run", "index", "color", "phase"), current))
            self.publisher.publish(String(data=json.dumps(payload)))
            self.next_send = now + 0.28
            self.last_sent = current
