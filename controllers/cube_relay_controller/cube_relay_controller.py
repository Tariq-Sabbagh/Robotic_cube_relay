"""Local Webots controller. The robot name selects the floor or platform role."""

import argparse
from pathlib import Path
import sys

from controller import Robot


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("stage", nargs="?", default="relay", choices=["relay", "bonus", "one"])
    parser.add_argument("cargo", nargs="?", default="plate", choices=["plate", "split"])
    args = parser.parse_args()

    project = Path(__file__).resolve().parents[2]
    sys.path.insert(0, str(project / "ros_ws/src/cube_relay"))
    try:
        import rclpy
    except ImportError as error:
        raise SystemExit(
            "Source /opt/ros/jazzy/setup.bash in Bash or /opt/ros/jazzy/setup.zsh in Zsh, then open Webots."
        ) from error
    from cube_relay.driver import RelayDriver

    robot = Robot()
    if robot.getName() not in ("robot_1", "robot_2"):
        raise SystemExit("Name the two youBots robot_1 and robot_2 in the Webots Scene Tree.")

    controller = RelayDriver()
    controller.start(robot, args.stage, args.cargo)
    timestep = int(robot.getBasicTimeStep())
    try:
        while robot.step(timestep) != -1:
            controller.step()
    finally:
        controller.stop()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
