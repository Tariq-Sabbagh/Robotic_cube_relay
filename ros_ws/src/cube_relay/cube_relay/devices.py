"""Device names and units for the single-arm Webots R2025a youBot."""

import math


class YouBotDevices:
    def __init__(self, robot):
        self.robot = robot
        self.timestep = int(robot.getBasicTimeStep())
        self.wheels = [self.device(f"wheel{i}") for i in range(1, 5)]
        self.wheel_sensors = [self.sensor(f"wheel{i}sensor") for i in range(1, 5)]
        self.arm = [self.device(f"arm{i}") for i in range(1, 6)]
        self.arm_sensors = [self.sensor(f"arm{i}sensor") for i in range(1, 6)]
        self.gripper = self.device("finger::left")
        self.finger_sensors = [
            self.sensor("finger::leftsensor"),
            self.sensor("finger::rightsensor"),
        ]
        for motor in self.wheels:
            motor.setPosition(float("inf"))
        self.stop()

    def device(self, name):
        device = self.robot.getDevice(name)
        if device is None:
            raise RuntimeError(f"{self.robot.getName()} is missing {name}")
        return device

    def sensor(self, name):
        sensor = self.device(name)
        sensor.enable(self.timestep)
        return sensor

    def stop(self):
        for motor in self.wheels:
            motor.setVelocity(0.0)

    def read_positions(self):
        """Return wheel and arm angles in radians and finger positions in meters."""
        return (
            [sensor.getValue() for sensor in self.wheel_sensors],
            [sensor.getValue() for sensor in self.arm_sensors],
            [sensor.getValue() for sensor in self.finger_sensors],
        )

    def ready(self):
        return all(math.isfinite(value) for values in self.read_positions() for value in values)
