"""Check guards with controlled peer messages before moving real simulated cubes."""

import json
import sys
import unittest
from unittest.mock import Mock, patch

# These tests run without Webots, so give Python an empty Robot class.
sys.modules["controller"] = Mock(Robot=type("Robot", (), {}))

from cube_relay.bonus import BonusController
from cube_relay.relay import RelayController
from cube_relay.robot_controller import jobs_from_tiles
from cube_relay.status import RelayStatus, read_status


RUN = "a" * 32


class RelayGuards(unittest.TestCase):
    def setUp(self):
        self.radio = RelayStatus(Mock(), 1)
        self.relay = RelayController.__new__(RelayController)
        self.relay.run_id = RUN
        self.relay.index = 1
        self.relay.color = "yellow"
        self.relay.state = "wait for acceptance"
        self.relay.radio = self.radio
        self.relay.stop_arm = Mock()
        self.relay.holding = Mock(return_value=False)
        self.relay.stop = Mock()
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
        self.relay.move_route = Mock(return_value=False)
        self.relay.robot_one(2.1)
        self.assertEqual(self.relay.state, "cross empty")
        self.relay.move_route.assert_called_once()

    def test_crossing_fails_when_robot_still_has_the_cube(self):
        self.relay.holding.return_value = True
        self.peer()
        self.relay.robot_one(2.0)
        self.assertTrue(self.relay.result.startswith("FAIL"))
        self.relay.stop.assert_called_once()

    def test_pair_crossing_requires_empty_plate_and_gripper(self):
        bonus = BonusController.__new__(BonusController)
        bonus.run_id = RUN
        bonus.index = 2
        bonus.state = "wait for pair acceptance"
        bonus.radio = self.radio
        bonus.holding = Mock()
        bonus.fail = Mock()
        bonus.go = Mock()
        self.peer(index=2, color="", phase="pair_accepted")
        for slots, holding in (({0}, False), (set(), True)):
            bonus.on_plate = slots
            bonus.holding.return_value = holding
            bonus.robot_one(2.0)
        self.assertEqual(bonus.fail.call_count, 2)
        bonus.go.assert_not_called()

    def test_missing_peer_times_out(self):
        self.relay.result = None
        self.relay.outgoing = (1, "yellow", "offered")
        self.relay.deadline = 4.0
        self.relay.node = Mock()
        with patch("cube_relay.relay.rclpy"):
            self.relay.update(4.1)
        self.assertEqual(self.relay.result, "FAIL wait for acceptance: timed out")
        self.relay.stop.assert_called_once()

    def test_bad_messages_are_ignored(self):
        for message in ("not JSON", "[]", "{}", '{"run": "a"}'):
            self.assertIsNone(read_status(message))
        self.peer()
        self.radio.receive(Mock(data="malformed"))
        self.assertTrue(self.radio.matches(RUN, 1, "accepted", "yellow"))

    def test_board_validation_keeps_order_and_rejects_duplicate_pickups(self):
        self.assertEqual(
            jobs_from_tiles(["yellow", "green", "red", "blue", "blue", "green", "yellow", "red"])[0],
            ("yellow", "blue"),
        )
        with self.assertRaises(ValueError):
            jobs_from_tiles(["yellow", "yellow", "red", "blue", "blue", "green", "yellow", "red"])


if __name__ == "__main__":
    unittest.main()
