"""BallDropperActuator (Tools/Payload/ball_dropper_actuator.py), stdlib unittest, no ROS needed:
    python3 -m unittest discover -s Tools/Payload/tests

- the four calls follow mhseals_nav/tasks/actuators.py: RUNNING while the actuator travels,
  UNVERIFIED on the node's success reply, FAILED on a rejection, a timeout or no call;
- available() needs the service and, once a status arrived, a ball left;
- drop_pose() puts the bows just short of the target, where the ball lands on its deck.
"""

import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ball_dropper_actuator import BOW_AHEAD, LANDING_AHEAD, BallDropperActuator, drop_pose  # noqa: E402


class Reply:
    def __init__(self, success, message):
        self.success, self.message = success, message


class Future:
    def __init__(self):
        self._result, self._done = None, False

    def done(self):
        return self._done

    def result(self):
        return self._result

    def finish(self, reply):
        self._result, self._done = reply, True


class Client:
    def __init__(self, ready=True):
        self.ready, self.calls = ready, []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.calls.append(Future())
        return self.calls[-1]


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class ActuatorTest(unittest.TestCase):
    def setUp(self):
        self.client, self.clock = Client(), Clock()
        self.dropper = BallDropperActuator(client=self.client, clock=self.clock, timeout=5.0)

    def test_a_drop_runs_then_is_unverified(self):
        self.assertTrue(self.dropper.available())
        self.assertEqual('FAILED', self.dropper.state(), 'nothing asked yet')
        self.dropper.start(('black_target_boat', 10.0, 2.0))
        self.assertEqual(1, len(self.client.calls))
        self.assertEqual('RUNNING', self.dropper.state())
        self.dropper.start(('black_target_boat', 10.0, 2.0))
        self.assertEqual(1, len(self.client.calls), 'one call at a time')
        self.client.calls[0].finish(Reply(True, 'Ball 1 dropped via actuator 1.'))
        self.assertEqual('UNVERIFIED', self.dropper.state(), 'no sensor sees the ball land')
        self.assertEqual('Ball 1 dropped via actuator 1.', self.dropper.last_message)

    def test_a_rejection_or_silence_fails(self):
        self.dropper.start(None)
        self.client.calls[0].finish(Reply(False, 'Rejected: no balls remaining.'))
        self.assertEqual('FAILED', self.dropper.state())
        self.dropper.start(None)
        self.clock.t = 5.1
        self.assertEqual('FAILED', self.dropper.state(), 'no reply in 5 s')
        self.dropper.stop()
        self.assertEqual('FAILED', self.dropper.state(), 'stopped: nothing pending')

    def test_available_needs_the_node_and_a_ball(self):
        self.dropper.on_status('{"actuators": [], "next_to_drop": 3, "balls_remaining": 0}')
        self.assertFalse(self.dropper.available(), 'empty')
        self.dropper.on_status('{"actuators": [], "next_to_drop": 0, "balls_remaining": 3}')
        self.assertTrue(self.dropper.available())
        self.dropper.on_status('not json')
        self.assertEqual(3, self.dropper.balls_remaining, 'a bad message is ignored')
        self.client.ready = False
        self.assertFalse(self.dropper.available(), 'no node')

    def test_drop_pose_noses_up_to_the_target(self):
        x, y, yaw, lands = drop_pose((10.0, 0.0), (0.0, 0.0), target_half_width=0.30)
        self.assertAlmostEqual(0.0, yaw)
        self.assertAlmostEqual(10.0 - (BOW_AHEAD + 0.03 + 0.30), x)
        self.assertAlmostEqual(0.0, y)
        self.assertTrue(lands, 'the ball lands between the near and far sides')
        x, y, yaw, lands = drop_pose((0.0, 5.0), (0.0, 0.0), target_half_width=0.30)
        self.assertAlmostEqual(math.pi / 2, yaw)
        self.assertAlmostEqual(5.0 - (BOW_AHEAD + 0.03 + 0.30), y)
        _, _, _, lands = drop_pose((10.0, 0.0), (0.0, 0.0), 0.30, clearance=0.20)
        self.assertFalse(lands, 'hanging back 0.2 m drops it in the water')
        self.assertGreater(LANDING_AHEAD, BOW_AHEAD, 'the ball clears the bows')


if __name__ == '__main__':
    unittest.main()
