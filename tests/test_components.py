"""Test the device logic with plain Python and simulated sensor readings."""

import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "controllers/cube_relay_controller"))
from arm import Arm, downward_pose
from movement import Movement, angle_error
from vision import Camera, jobs_from_tiles


def make_movement():
    devices = {}
    robot = Mock()
    robot.getBasicTimeStep.return_value = 16
    robot.getDevice.side_effect = lambda name: devices.setdefault(name, Mock())
    movement = Movement(robot)
    devices["base_gps"].getValues.return_value = (0.0, 0.0, 0.1)
    devices["base_imu"].getRollPitchYaw.return_value = (0.0, 0.0, 0.0)
    return movement, devices


class MovementTests(unittest.TestCase):
    def test_strafe_wheel_directions(self):
        movement, devices = make_movement()
        movement.drive(0.0, 0.10, 0.0)
        speeds = [devices[f"wheel{i}"].setVelocity.call_args.args[0] for i in range(1, 5)]
        self.assertEqual(speeds, [2.0, -2.0, -2.0, 2.0])

    def test_docking_switches_to_stop(self):
        movement, devices = make_movement()
        self.assertFalse(movement.dock((0.2, 0.0, 0.0)))
        self.assertGreater(devices["wheel1"].setVelocity.call_args.args[0], 0)
        devices["base_gps"].getValues.return_value = (0.197, 0.0, 0.1)
        self.assertTrue(movement.dock((0.2, 0.0, 0.0)))
        for motor in movement.wheels:
            motor.setVelocity.assert_called_with(0.0)
        self.assertAlmostEqual(angle_error(-math.pi + 0.1, math.pi - 0.1), 0.2)

    def test_route_waits_at_each_waypoint_and_resets(self):
        movement, _ = make_movement()
        movement.dock = Mock(return_value=True)
        route = [(0.1, 0.0, 0.0), (0.2, 0.0, 0.0)]
        for now in (0.0, 0.1, 0.21, 0.22):
            self.assertFalse(movement.follow(route, now))
        self.assertTrue(movement.follow(route, 0.43))
        self.assertTrue(movement.follow(route, 0.5))
        self.assertEqual([call.args[0] for call in movement.dock.call_args_list], route)
        movement.reset_route()
        self.assertFalse(movement.follow(route, 1.0))
        movement.dock.assert_called_with(route[0], 0.20)


class ArmTests(unittest.TestCase):
    def test_plate_pick_waits_for_joint_and_gripper_feedback(self):
        movement, _ = make_movement()
        arm = Arm(movement)
        for joint, sensor in zip(arm.joints, arm.joint_sensors):
            joint.getMinPosition.return_value = -math.pi
            joint.getMaxPosition.return_value = math.pi
            sensor.getValue.return_value = 0.0

        arm.start_plate(0, pick=True, now=0.0)
        self.assertIsNone(arm.error)
        self.assertFalse(arm.done)

        now = 0.0
        for angles, gap in arm.moves:
            for sensor, angle in zip(arm.joint_sensors, angles):
                sensor.getValue.return_value = angle
            for finger in arm.fingers:
                finger.getValue.return_value = 0.012 if gap < 0.006 else gap
            now += 0.8
            arm.step(now)

        self.assertTrue(arm.done)
        self.assertTrue(arm.holding())
        for finger in arm.fingers:
            finger.getValue.return_value = 0.001
        self.assertFalse(arm.holding())

    def test_unreachable_grip(self):
        with self.assertRaisesRegex(ValueError, "unreachable grip point"):
            downward_pose(2.0, 0.0, 0.0, 0.0)


class VisionTests(unittest.TestCase):
    def test_reads_color_and_locates_cube_from_pixels(self):
        movement, devices = make_movement()
        sensor = devices["color_camera"] = Mock()
        sensor.getWidth.return_value = 8
        sensor.getHeight.return_value = 8
        sensor.getFov.return_value = 0.72
        sensor.getImage.return_value = bytes((20, 35, 185, 255)) * 64
        camera = Camera(movement)
        self.assertEqual(camera.tile_color(), "red")
        x, y, z = camera.cube_position("red", (0.42, 0.0, 0.025))
        self.assertAlmostEqual(x, 0.42)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(z, 0.025)
        self.assertIsNone(camera.cube_position("green", (0.42, 0.0, 0.025)))
        sensor.getImage.return_value = bytes((95, 95, 95, 255)) * 64
        self.assertIsNone(camera.tile_color())

    def test_pairs_board_rows_and_rejects_repeated_pickup(self):
        tiles = ["yellow", "green", "red", "blue", "blue", "blue", "green", "yellow"]
        self.assertEqual(jobs_from_tiles(tiles),
                         [("yellow", "blue"), ("green", "blue"), ("red", "green"), ("blue", "yellow")])
        tiles[1] = "yellow"
        with self.assertRaisesRegex(ValueError, "each pickup color once"):
            jobs_from_tiles(tiles)


if __name__ == "__main__":
    unittest.main()
