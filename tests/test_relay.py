"""Check guards with controlled peer messages before moving real simulated cubes."""

import json
import unittest
from unittest.mock import Mock

from cube_relay.arm import CLOSED, Arm
from cube_relay.bonus import BonusRelay
from cube_relay.relay import Relay
from cube_relay.status import RelayStatus, read_status
from cube_relay.vision import jobs_from_tiles


RUN = "a" * 32


class RelayGuards(unittest.TestCase):
    def setUp(self):
        self.radio = RelayStatus(Mock(), 1)
        self.relay = Relay.__new__(Relay)
        self.relay.run = RUN
        self.relay.index = 1
        self.relay.color = "yellow"
        self.relay.state = "wait for acceptance"
        self.relay.radio = self.radio
        self.relay.arm = Mock()
        self.relay.arm.holding.return_value = False
        self.relay.devices = Mock()
        self.relay.role = 1
        self.relay.log = Mock()

    def peer(self, run=RUN, index=1, color="yellow", phase="accepted"):
        message = Mock(data=json.dumps({"run": run, "index": index, "color": color, "phase": phase}))
        self.radio.receive(message)

    def test_crossing_waits_for_the_current_cube_and_phase(self):
        for fields in (
            {"run": "b" * 32},
            {"index": 2},
            {"color": "red"},
            {"phase": "presented"},
        ):
            self.peer(**fields)
            self.relay.robot_one(1.0)
            self.assertEqual(self.relay.state, "wait for acceptance")
        self.peer()
        self.relay.robot_one(2.0)
        self.assertEqual(self.relay.state, "cross empty")
        self.relay.drive = Mock(return_value=False)
        self.relay.robot_one(2.1)
        self.assertEqual(self.relay.state, "cross empty")
        self.relay.drive.assert_called_once()

    def test_crossing_fails_when_robot_still_has_the_cube(self):
        self.relay.arm.holding.return_value = True
        self.peer()
        self.relay.robot_one(2.0)
        self.assertTrue(self.relay.result.startswith("FAIL"))
        self.relay.devices.stop.assert_called_once()

    def test_pair_crossing_requires_empty_plate_and_gripper(self):
        bonus = BonusRelay.__new__(BonusRelay)
        bonus.run = RUN
        bonus.index = 2
        bonus.state = "wait for pair acceptance"
        bonus.radio = self.radio
        bonus.arm = Mock()
        bonus.fail = Mock()
        bonus.go = Mock()
        self.peer(index=2, color="", phase="pair_accepted")
        for slots, holding in (({0}, False), (set(), True)):
            bonus.on_plate = slots
            bonus.arm.holding.return_value = holding
            bonus.robot_one(2.0)
        self.assertEqual(bonus.fail.call_count, 2)
        bonus.go.assert_not_called()

    def test_missing_peer_times_out(self):
        self.relay.result = None
        self.relay.outgoing = (1, "yellow", "offered")
        self.relay.deadline = 4.0
        self.relay.step(4.1)
        self.assertEqual(self.relay.result, "FAIL wait for acceptance: timed out")
        self.relay.devices.stop.assert_called_once()

    def test_bad_messages_are_ignored(self):
        for message in ("not JSON", "[]", "{}", '{"run": "a"}'):
            self.assertIsNone(read_status(message))
        self.peer()
        self.radio.receive(Mock(data="malformed"))
        self.assertTrue(self.radio.matches(RUN, 1, "accepted", "yellow"))

    def test_gripper_stays_centered_and_detects_an_empty_grasp(self):
        arm = Arm.__new__(Arm)
        arm.grasp_commanded = True
        held = 0.0138  # each finger position with a centered 50 mm cube
        # The first finger stops at CLOSED, so this is how far a held cube can slide sideways.
        self.assertLess(held - CLOSED, 0.003)
        for fingers, expected in (((held, held), True), ((0.0161, 0.0115), True), ((CLOSED, CLOSED), False)):
            arm.fingers = [Mock(getValue=Mock(return_value=value)) for value in fingers]
            self.assertEqual(arm.holding(), expected)

    def test_board_validation_keeps_order_and_rejects_duplicate_pickups(self):
        self.assertEqual(
            jobs_from_tiles(["yellow", "green", "red", "blue", "blue", "green", "yellow", "red"])[0],
            ("yellow", "blue"),
        )
        with self.assertRaises(ValueError):
            jobs_from_tiles(["yellow", "yellow", "red", "blue", "blue", "green", "yellow", "red"])


if __name__ == "__main__":
    unittest.main()
