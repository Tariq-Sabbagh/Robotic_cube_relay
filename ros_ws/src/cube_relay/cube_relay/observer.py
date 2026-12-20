"""Test observer. Controllers never receive positions from this supervisor."""

import math

from .arena import NEAR_PAD


class TrialObserver:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        self.cube = self.robot.getFromDef("CUBE_YELLOW")
        self.highest = 0.0
        self.stable_since = None
        self.reported = False

    def stop(self):
        pass

    def step(self):
        if self.reported:
            return
        now = self.robot.getTime()
        x, y, z = self.cube.getPosition()
        self.highest = max(self.highest, z)
        if self.highest > 0.17 and math.dist((x, y, z), NEAR_PAD) < 0.035:
            if self.stable_since is None:
                self.stable_since = now
            elif now - self.stable_since > 1.0:
                print(f"ARM_OBSERVER PASS cube peak {self.highest:.3f} m, resting at {(x, y, z)}", flush=True)
                self.reported = True
        else:
            self.stable_since = None
        if now > 47.0 and not self.reported:
            print(f"ARM_OBSERVER FAIL cube peak {self.highest:.3f} m, now at {(x, y, z)}", flush=True)
            self.reported = True
