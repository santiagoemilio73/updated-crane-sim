"""The ball dropper as an mhseals_nav delivery actuator, over the team's ball_dropper_control node.

mhseals_nav/tasks/actuators.py defines what a delivery actuator is (available, start, state, stop)
and the Deliver leaf in tasks/behaviours.py drives it. This class implements those four calls on
top of the team node's ROS interface (MHSeals/ball_dropper_control):

    /ball_dropper/drop_ball   std_srvs/Trigger   opens the next actuator (1, 2, 3); replies after
                                                 its 1.0 s travel, or at once with "Rejected: ..."
    /ball_dropper/status      std_msgs/String    JSON {actuators, next_to_drop, balls_remaining}

The crane sim (--crane-payload) serves the same interface with the same replies, so this file
runs unchanged against the sim and against the boat. To use it in mhseals_nav, copy it next to
tasks/actuators.py and fit it where the runner builds its actuators:

    from mhseals_nav.tasks.ball_dropper_actuator import BallDropperActuator
    actuators = {'ball_dropper': BallDropperActuator(node)}     # node: the runner's rclpy Node
    # and in the mission YAML: capabilities: {ball_dropper: true, ...}

Evidence: the boat has no sensor that sees a ball land in the target, so an accepted drop is
'UNVERIFIED' (Deliver counts it as delivered, reported as unverified). The sim's referee judges
the landing from course truth.

Approach: the dropper is a gravity chute pitched 45 degrees down over the bow, so a ball lands
only about 0.6 m ahead of the boat's origin (see Docs/Payload.md). The boat must nose up to the
black vessel before it drops: drop_pose() gives that pose. The 1.5 m standoff in
config/tasks/supply_drop.yaml is a viewing distance and is too far to drop from.
"""

import json
import math
import time

DROP_SERVICE = '/ball_dropper/drop_ball'
STATUS_TOPIC = '/ball_dropper/status'

# From the team CAD and the sim (Docs/Payload.md): where a dropped ball lands ahead of the boat's
# origin (base_link), at a 0.3 m deck, and how far the bows reach. LANDING_AHEAD holds for a raised
# mount (tube exit 0.40 m above base_link). Seated on the electronics box (the sim's default now) a
# ball never reaches a 0.3 m deck; set this again once the team settles the mount.
LANDING_AHEAD = 0.585   # m, the three stages land 0.56 to 0.61 m ahead
BOW_AHEAD = 0.534       # m, the hull tips


class BallDropperActuator:
    """available() / start(target) / state() / stop(), as mhseals_nav/tasks/actuators.py asks."""

    def __init__(self, node=None, client=None, timeout=5.0, clock=time.monotonic):
        """``node``: an rclpy Node (the client and status subscription are made on it). Tests pass
        ``client`` instead: anything with service_is_ready() and call_async(request) -> future."""
        self._request = None
        if client is None:
            from std_msgs.msg import String
            from std_srvs.srv import Trigger
            client = node.create_client(Trigger, DROP_SERVICE)
            node.create_subscription(String, STATUS_TOPIC, lambda m: self.on_status(m.data), 10)
            self._request = Trigger.Request
        self._client = client
        self._timeout = timeout
        self._clock = clock
        self._future = None
        self._started = None
        self._status = None
        self.last_message = ''

    def on_status(self, data):
        """A /ball_dropper/status message (its JSON string)."""
        try:
            self._status = json.loads(data)
        except ValueError:
            pass

    @property
    def balls_remaining(self):
        """From the last status, or None before the first one."""
        return None if self._status is None else self._status.get('balls_remaining')

    def available(self):
        """The node answers and, once its status is known, still holds a ball."""
        if not self._client.service_is_ready():
            return False
        return self.balls_remaining is None or self.balls_remaining > 0

    def start(self, target):
        """Ask for one ball; never blocks. ``target`` (label, x, y) is not needed: the boat is
        already at the drop pose when Deliver runs."""
        if self._future is not None and not self._future.done():
            return
        request = self._request() if self._request is not None else None
        self._future = self._client.call_async(request)
        self._started = self._clock()
        self.last_message = ''

    def state(self):
        """RUNNING while the actuator travels; UNVERIFIED once the node says the ball dropped;
        FAILED on a rejection (empty, busy, not closed), no call made, or no reply in time."""
        if self._future is None:
            return 'FAILED'
        if not self._future.done():
            if self._clock() - self._started > self._timeout:
                self.last_message = f'no reply from {DROP_SERVICE} in {self._timeout} s'
                return 'FAILED'
            return 'RUNNING'
        result = self._future.result()
        if result is None:
            self.last_message = 'the call failed'
            return 'FAILED'
        self.last_message = result.message
        return 'UNVERIFIED' if result.success else 'FAILED'

    def stop(self):
        """Forget the call. An actuator already moving finishes its travel: the node cannot stop it."""
        self._future = None


def drop_pose(target_xy, boat_xy, target_half_width, clearance=0.03):
    """Where the boat's origin should be, and its heading, to drop on a target vessel: facing the
    target's centre from the boat's side, the bows ``clearance`` m short of its near side.

    Returns (x, y, yaw, lands_on_deck): lands_on_deck is False when, at that distance, the ball
    would land short of or past the deck (a target narrower than the drop can reach)."""
    tx, ty = target_xy
    bx, by = boat_xy
    yaw = math.atan2(ty - by, tx - bx)
    reach = BOW_AHEAD + clearance + target_half_width     # boat origin to target centre
    near, far = reach - target_half_width, reach + target_half_width
    lands = near <= LANDING_AHEAD <= far
    return tx - reach * math.cos(yaw), ty - reach * math.sin(yaw), yaw, lands
