"""Test-only Webots controller that reuses the read-only relay observer."""

import os
from pathlib import Path
import sys
from types import SimpleNamespace

import rclpy
from controller import Supervisor


def main():
    project = Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(project / "ros_ws/src/cube_relay"))
    from cube_relay.observer import RelayObserver

    os.environ["CUBE_RELAY_STAGE"] = sys.argv[1]
    os.environ["CUBE_RELAY_CARGO"] = "plate"
    robot = Supervisor()
    observer = RelayObserver()
    observer.init(SimpleNamespace(robot=robot), {})
    timestep = int(robot.getBasicTimeStep())
    try:
        while robot.step(timestep) != -1:
            observer.step()
    finally:
        observer.stop()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
