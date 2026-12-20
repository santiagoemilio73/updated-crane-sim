# Boat payload: ball dropper and water gun (RoboBoat Task 4)

RoboBoat's Task 4 (supply drop, the 2027 "Delivery Run") scores delivering racquetballs and water to
target vessels: black hulls with a black plus take balls, yellow or orange hulls with a black triangle take
water. The course already places those hulls (`Assets/Scripts/Course/RoboBoat/Tasks/SupplyDropTask.cs`).
This page covers the boat's side: the team's ball dropper (the CAD part, commanded like the team's
`ball_dropper_control` node) and a water gun the autonomy stack can fire in the sim, hull receivers that notice
a delivery, the referee check that scores it, and the boat-side actuator for mhseals_nav.

## Turning it on

Start the player with `--crane-payload`. Without it nothing on this page exists in the run. Through `crane sim up`,
extra player flags go after `--`:

```bash
crane sim up roboboat-high -- --crane-payload
```

```text
--crane-payload                 fit the ball dropper and the water gun, and a receiver on every supply-drop hull
--crane-dropper-exit x,y,z      the dropper tube's lower end, ROS body frame (m; x forward, y left, z up),
                                default 0.50,0.15,0.40
--crane-dropper-pitch DEG       the tube's slope down toward the bow, default 45 (the CAD)
--crane-ball-topic T            the tether pin alias for drop_ball, default /pins/ball_dropper ("none": off)
--crane-water-topic T           default /pins/water_gun
--crane-water-speed V           m/s at the nozzle, default 6.5
--crane-water-pitch DEG         default 18
--crane-water-mount x,y,z       default 0.50,0,0.35
```

The player logs `CRANE_PAYLOAD_FITTED ...` once the dropper and the gun are on the boat.

## The ball dropper

### Shape: the team CAD

The dropper on the sim boat is the CAD part itself: `Part 1 (5)` of the team's `Final Boat Assembly` export,
a 60 mm tube 317.5 mm (12.5 in) long with the actuator housing on top. It is the same tube as the
`ball_dropper` mesh in Liam's blastoise model (`Assets/Robot Descriptions/blastoise/meshes/stl/`), which sets
the tube at 45 degrees. The STL is shipped as `Assets/Resources/Payload/ball_dropper_cad.bytes` and loaded at
run time (`StlMesh.cs`), so a newer CAD export replaces it file for file.

The tube is pitched 45 degrees down toward the bow. Three racquetballs (57.15 mm, 40 g) wait in it, one at each
of the three linear actuators, top to bottom actuator 1, 2, 3 (the team's three-stage dropper: TDR, "three
linear actuators release racquetballs in sequence"). Opening an actuator lets its ball go: it rolls down the
tube (a thin-walled ball: a = g sin 45 / (1 + 2/3) = 4.16 m/s^2) and leaves the lower end as a rigidbody, carried
at the boat's velocity:

| actuator | ball centre up the tube from the exit | speed at the exit | roll time |
|---|---|---|---|
| 1 (top) | 0.175 m | 1.21 m/s | 0.29 s |
| 2 | 0.110 m | 0.96 m/s | 0.23 s |
| 3 (bottom) | 0.045 m | 0.61 m/s | 0.15 s |

**Where it sits.** The CAD export has the part's shape but not its place on the boat (its parts come in
their own frames), and the team's placed model (`roboboat_blastoise.blend`) is not in this repo. So the sim
seats it by the CAD's own mount: the clamp collar with side tabs 140 mm down the tube (34 mm radius over the
30 mm tube) rests on the electronics box's front top edge (body frame x 0.270, z 0.290), port of the camera
(y 0.15), and the tube slopes 45 degrees forward over the bow gap. Its exit is then at x 0.419, y 0.15,
z 0.189. Nothing holds it up but the box: there is no stand-in post. When the real mount is known, pass it with
`--crane-dropper-exit x,y,z` (and change `DropperSettings.Cad()`).

**What this seat means for delivery.** From here a ball leaves about 0.26 m above the water (with the boat's
origin about 0.07 m up) and about 0.12 m behind the bows, between the hulls. That is under the referee's catch
volume (from 0.30 m above the water) and short of anything ahead of the bows, so from this seat a ball falls
into the water between the hulls. To land on a target ahead, the exit has to clear the bows and the deck: a
45 degree, 317.5 mm tube drops 0.22 m from its top end to its exit, so its top end has to be about 0.17 m above
the box top and further forward. That needs a riser or bracket that the export does not place. This is the open
question for the team.

### Commanding it: the team node's interface

The sim serves the team's ball dropper node (`MHSeals/ball_dropper_control`) one for one, with the same names,
the same checks and the same reply messages, so code written against the sim runs on the boat unchanged:

| ROS | type | what it does |
|---|---|---|
| `/ball_dropper/drop_ball` | std_srvs/Trigger | open the next actuator (1, then 2, then 3) |
| `/ball_dropper/open_actuator_N` | std_srvs/Trigger | open actuator N (1..3); also releases the ball it holds |
| `/ball_dropper/close_actuator_N` | std_srvs/Trigger | close actuator N; in the sim this also loads a ball there |
| `/ball_dropper/mark_loaded` | std_srvs/Trigger | reset the drop counter after a load |
| `/ball_dropper/status` | std_msgs/String | `{"actuators": [{"id": 1, "state": "CLOSED"}, ...], "next_to_drop": 0, "balls_remaining": 3}`, at every change and once a second |

Each accepted call replies after the actuator's 1.0 s travel, as the real service blocks; a rejected one replies
at once (`Rejected: no balls remaining.`, `Rejected: an actuator is currently transitioning.`,
`Rejected: actuator 2 is not closed (state=OPEN).`, ...). Every run starts loaded: three balls, all closed.
A rising edge on `/pins/ball_dropper` (std_msgs/Float64 0 to 1) is the same as `drop_ball`, for tether.

```bash
ros2 service call /ball_dropper/drop_ball std_srvs/srv/Trigger      # one ball
ros2 topic echo /ball_dropper/status                                # what is left
# reload as load_dropper.py does: open all, then close 3, 2, 1, then mark_loaded
for n in 1 2 3; do ros2 service call /ball_dropper/open_actuator_$n std_srvs/srv/Trigger; done
for n in 3 2 1; do ros2 service call /ball_dropper/close_actuator_$n std_srvs/srv/Trigger; done
ros2 service call /ball_dropper/mark_loaded std_srvs/srv/Trigger
```

### Completing the task with it (and on the boat)

RoboBoat Task 4 asks for racquetballs delivered onto the black target vessel(s) (2026 rules: up to three;
2027 primer: Core, Advanced and Disruptive tiers by vessel count). A 45 degree gravity chute throws a ball only
a little way. From the earlier, raised mount (exit at z 0.40, which needed the stand-in post), with the boat's
origin about 0.07 m above the water, the three balls landed **0.56 to 0.61 m ahead of the boat's origin** at
a 0.3 m deck. The bows reach 0.534 m. So the boat had to nose up to the black vessel, bows within about 5 cm
of its near side, and then drop. From the seat on the box (above) the balls do not reach the deck at all.

`Tools/Payload/ball_dropper_actuator.py` is the boat-side piece for mhseals_nav, ready to copy into
`mhseals_nav/tasks/`:

- `BallDropperActuator(node)` implements the four calls of `tasks/actuators.py` over `/ball_dropper/drop_ball`
  and `/ball_dropper/status`: `available()` (the node answers and a ball is left), `start(target)`, `state()`
  (`RUNNING` while the actuator travels, `UNVERIFIED` once the node says the ball dropped, `FAILED` on a
  rejection or no reply in 5 s) and `stop()`. Fit it as `actuators={'ball_dropper': BallDropperActuator(node)}`
  and set `capabilities: {ball_dropper: true}` in the mission.
- `drop_pose(target_xy, boat_xy, target_half_width)` gives the pose to drive to before `Deliver`: facing the
  target, bows 3 cm short of its near side, and whether the ball then lands on its deck.

What mhseals_nav still needs for the ball branch (its owner's call): `supply_drop.yaml`'s `standoff: 1.5` is a
viewing distance; the tree should drive to `drop_pose` between viewing the black vessel and `Deliver`, and
`count: 3` maps onto the three actuators. Tests: `python3 -m unittest discover -s Tools/Payload/tests`.

## The water gun

- **Water gun** (`/pins/water_gun`): sprays while the value is 0.5 or more, and goes safe (off) once no
  command has arrived for 1 s, like tether's `timeout=1.0` switch. Keep publishing to keep it on. The topic is
  astro_dock tether's pin, `std_msgs/Float64`, so a driver written against tether works against the sim.

```bash
ros2 topic pub -r 5 /pins/water_gun std_msgs/msg/Float64 "{data: 1.0}"   # water for as long as this runs
```

The default aims at the team's 3.0 m standoff (`mhseals_nav/config/tasks/supply_drop.yaml`): drag-free range
about 2.53 m from the nozzle (`PayloadTests` pins it). The gun is not yet modelled from the CAD; that is next.

## What the sim does

- **Balls** are 57.15 mm, 40 g rigidbodies (`Assets/Scripts/Controllers/Payload/PayloadBall.cs`), released at
  the tube's exit with the boat's own velocity added. They ignore the boat's colliders, bounce off everything
  else, and are gone once they fall a metre below the boat (into the water) or after 30 s.
- **Water** is simulated droplets, not rigidbodies (`WaterGun.cs`): 40 a second, a 2 degree spread, gravity
  and a light drag, raycast each physics step. A droplet that meets a hull tells its receiver; one that meets
  anything else stops there.
- **Receivers** (`Assets/Scripts/Course/Runtime/PayloadReceiver.cs`) sit on every supply-drop hull:
  - a catch volume over the deck (1.4 x the hull's footprint radius square, 0.30 m tall): a ball that enters
    it falling (not rising) is held there and counted. The hull's convex collider has no well, so the volume
    stands in for one.
  - a water clock: it runs while droplets keep landing on any part of the hull (hull or sail), within 0.25 s
    of the last one.

Both are simplifications of the real targets: the real ball has to land in the boat's well, and the real
water has to hit the target on the sail. Tighten them when the team knows the real targets' geometry.

## What it logs, and how it is scored

Each receiver writes the running total of what reached its hull to the session's `states.jsonl`
(`CourseStateRegistry.Log`), as `{t_sim, id, value}` lines:

```json
{"t_sim": 0.0, "id": "supply_drop.ball1.ball", "value": "0"}
{"t_sim": 0.0, "id": "supply_drop.ball1.water", "value": "0.0"}
{"t_sim": 41.3, "id": "supply_drop.ball1.ball", "value": "1"}
```

A fitted run starts with a 0 for every hull, which is how the referee tells "nothing delivered" from "no
payload on this run". `Tools/Sim/course_truth.py explain` turns the lines into supply-drop facts, and
`judge/packs/roboboat_course/referee.py` judges them:

| verdict | when |
| --- | --- |
| N/A | no payload lines at all (the run had no `--crane-payload`) |
| PASS | at least one delivery (a ball in a ball hull, or 3 s or more of water on a water hull, as astro_dock's actuator HIT evidence), nothing delivered to the wrong kind of hull, no contact |
| FAIL | otherwise; the checks say which part failed |

```bash
python3 -m judge.packs.roboboat_course SESSION_DIR supply_drop
python3 Tools/Sim/course_truth.py explain SESSION_DIR
```

Referee fixtures: `Tools/RoboBoat/tests/referee/supply_*` (written by `make_referee.py`).

## Not done yet

- The water gun is not yet the CAD's (pump `MDP-100-*`, nozzle and mount); that is the next step.
- The dropper's mount on the boat is an estimate (see "Where it sits"); measure it on the boat or take it from
  the placed CAD model.
- mhseals_nav still uses stand-ins for both actuators; `Tools/Payload/ball_dropper_actuator.py` is the ball
  dropper's, and the tree needs a drive-to-`drop_pose` step before it delivers a ball.
- The sim does not publish `/pins/state` for the water gun pin.
- RoboCommand's choice of target vessel (2027 rules) is not modelled; every delivery to the right kind of
  hull counts.
