"""Start the Webots devices and run one mission step per simulation tick."""

import argparse

from controller import Robot

from arm import Arm
from mission import Mission
from movement import Movement
from vision import Camera


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("stage", nargs="?", default="relay", choices=["relay", "bonus", "one"])
    parser.add_argument("cargo", nargs="?", default="plate", choices=["plate", "split"])
    args = parser.parse_args()

    try:
        from communication import Radio
    except ImportError as error:
        raise SystemExit(
            "Source /opt/ros/jazzy/setup.bash in Bash or /opt/ros/jazzy/setup.zsh in Zsh, then open Webots."
        ) from error

    robot = Robot()
    name = robot.getName()
    if name not in ("robot_1", "robot_2"):
        raise SystemExit("Set the youBot names to robot_1 and robot_2 in the Webots Scene Tree.")

    movement = Movement(robot)
    arm = Arm(movement)
    camera = Camera(movement)
    radio = Radio(name, 1 if name == "robot_1" else 2)
    counts = {"robot": name, "wheels": len(movement.wheels), "arm": len(arm.joints), "fingers": len(arm.fingers)}
    printed_result = False
    try:
        mission = Mission(movement, arm, camera, radio, args.stage, args.cargo)
        while robot.step(movement.timestep) != -1:
            if not movement.ready() or not arm.ready():
                continue
            now = robot.getTime()
            radio.poll()
            mission.step(now)
            radio.report_devices(counts, now)
            if mission.result and not printed_result:
                radio.log(f"{args.stage.upper()} {name} {mission.result}")
                printed_result = True
    finally:
        radio.close()


if __name__ == "__main__":
    main()
