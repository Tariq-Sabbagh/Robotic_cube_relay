"""Webots panel. Changes the tile and cube colors, then starts the simulation."""

import json
import os
import time

from controller import Supervisor

from cube_relay.arena import CUBE_COLORS


# same baseColor values as the zones in cube_relay.wbt
PALETTE = {
    "yellow": [0.92, 0.66, 0.045],
    "red": [0.76, 0.085, 0.075],
    "green": [0.10, 0.46, 0.24],
    "blue": [0.075, 0.31, 0.73],
}


class PanelController(Supervisor):
    def __init__(self):
        Supervisor.__init__(self)
        self.timestep = int(self.getBasicTimeStep())
        self.started = False

        # Webots waits for every controller, so this pauses before the robots move
        self.simulationSetMode(self.SIMULATION_MODE_PAUSE)
        self.step(0)

        # tiles 1 to 8, then the cubes from west to east
        self.tiles = [self.color_field(f"TILE_{index:02}") for index in range(1, 9)]
        self.cubes = [self.color_field(f"CUBE_{color.upper()}") for color in CUBE_COLORS]

    def color_field(self, name):
        shape = self.getFromDef(name).getField("children").getMFNode(0)
        appearance = shape.getField("appearance").getSFNode()
        return appearance.getField("baseColor")

    def send_board(self):
        board = {
            "tiles": [color_name(field.getSFColor()) for field in self.tiles],
            "cubes": [color_name(field.getSFColor()) for field in self.cubes],
            "stage": os.getenv("CUBE_RELAY_STAGE", "relay"),
            "started": self.started,
        }
        self.wwiSendText(json.dumps(board))

    def set_colors(self, fields, colors):
        if len(colors) != len(fields) or any(color not in PALETTE for color in colors):
            print(f"PANEL ignored {colors}", flush=True)
            return
        for field, color in zip(fields, colors):
            field.setSFColor(PALETTE[color])

    def start(self, speed):
        self.started = True
        print(f"PANEL started, tiles {[color_name(field.getSFColor()) for field in self.tiles]}", flush=True)
        if speed == "fast":
            self.simulationSetMode(self.SIMULATION_MODE_FAST)
        else:
            self.simulationSetMode(self.SIMULATION_MODE_REAL_TIME)

    def read_message(self, text):
        # the first message from Webots is plain text, the page sends JSON
        try:
            message = json.loads(text)
        except ValueError:
            return

        # Robot 1 reads the board once, so later changes would do nothing
        if not self.started:
            if "tiles" in message:
                self.set_colors(self.tiles, message["tiles"])
            if "cubes" in message:
                self.set_colors(self.cubes, message["cubes"])
            if "start" in message:
                self.start(message["start"])
        self.send_board()

    def run(self):
        # step(0) lets the panel work while the simulation is paused
        while self.step(self.timestep if self.started else 0) != -1:
            text = self.wwiReceiveText()
            while text:
                self.read_message(text)
                text = self.wwiReceiveText()
            if not self.started:
                # the Play button in Webots also starts the robots
                self.started = self.simulationGetMode() != self.SIMULATION_MODE_PAUSE
                time.sleep(0.05)


def color_name(rgb):
    # closest of the four colors
    return min(PALETTE, key=lambda name: sum((a - b) ** 2 for a, b in zip(PALETTE[name], rgb)))


if __name__ == "__main__":
    robot = PanelController()
    robot.run()
