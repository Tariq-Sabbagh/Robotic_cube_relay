"""cube_relay_controller controller."""

import argparse
from pathlib import Path
import sys

# the robot classes are in the ROS package of this project
PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT / "ros_ws/src/cube_relay"))

try:
    import rclpy
except ImportError as error:
    raise SystemExit(
        "Source /opt/ros/jazzy/setup.bash in Bash or /opt/ros/jazzy/setup.zsh in Zsh, then open Webots."
    ) from error

from cube_relay.driver import create_controller


# controllerArgs in Webots, for example ["bonus", "split"]
parser = argparse.ArgumentParser()
parser.add_argument("stage", nargs="?", default="relay", choices=["relay", "bonus", "one"])
parser.add_argument("cargo", nargs="?", default="plate", choices=["plate", "split"])
args = parser.parse_args()

robot = create_controller(args.stage, args.cargo)
robot.run()
