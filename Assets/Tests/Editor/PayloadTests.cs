using System.Collections.Generic;
using System.Threading.Tasks;
using NUnit.Framework;
using RosMessageTypes.Std;
using Sim.Controllers;
using Sim.Controllers.Payload;
using UnityEngine;

namespace Sim.Tests.Editor {
    /// <summary>The Task 4 payload on the boat: mounts and launches are in the boat's ROS body frame; the ball
    /// dropper is the team CAD part with the team node's rules, replies, 1 s travel and status, and rolls each ball
    /// out of its tube; the water gun reaches the team's 3.0 m standoff (mhseals_nav tasks/supply_drop.yaml), sprays
    /// only while commanded inside its timeout and lands droplets on a target.</summary>
    public sealed class PayloadTests {
        readonly List<GameObject> made = new List<GameObject>();

        GameObject Make(string name) {
            var go = new GameObject(name);
            made.Add(go);
            return go;
        }

        [TearDown]
        public void Clean() {
            foreach (GameObject go in made)
                if (go != null) Object.DestroyImmediate(go);
            made.Clear();
            foreach (PayloadBall ball in Object.FindObjectsByType<PayloadBall>(FindObjectsInactive.Include))
                Object.DestroyImmediate(ball.gameObject);
        }

        [Test]
        public void TheWaterDefaultReachesTheTeamsStandoff() {
            // drag-free and at launch height: the nozzle is 0.50 m ahead of the hull centre (supply_drop.yaml: 3.0 m)
            float water = PayloadGeometry.Range(PayloadFlags.WaterSpeed, PayloadFlags.WaterPitchDeg, 0f);
            Assert.AreEqual(3.0f - PayloadFlags.WaterMount.x, water, 0.15f, "water");
            Assert.IsNaN(PayloadGeometry.Range(1f, 0f, -1f), "a flat 1 m/s throw never climbs 1 m");
        }

        [Test]
        public void MountsAndLaunchesAreInTheRosBodyFrame() {
            Quaternion yawed = Quaternion.Euler(0f, 37f, 0f);
            Quaternion ros = RoboBoatRosFrame.Rotation(yawed);
            Vector3 origin = new Vector3(2f, 0.1f, -3f);
            AssertNear(origin + ros * Vector3.forward, PayloadGeometry.MountWorld(origin, yawed, new Vector3(1f, 0f, 0f)), "x is the bow");
            AssertNear(origin + ros * Vector3.left, PayloadGeometry.MountWorld(origin, yawed, new Vector3(0f, 1f, 0f)), "y is port");
            AssertNear(origin + Vector3.up, PayloadGeometry.MountWorld(origin, yawed, new Vector3(0f, 0f, 1f)), "z is up");
            AssertNear(ros * Vector3.forward * 2f, PayloadGeometry.LaunchVelocity(yawed, 2f, 0f, Vector3.zero), "level, along the bow");
            AssertNear(Vector3.up * 2f + Vector3.right, PayloadGeometry.LaunchVelocity(yawed, 2f, 90f, Vector3.right), "straight up, carried");
        }

        [Test]
        public void TheDropperFollowsTheTeamNodesRulesAndReplies() {
            var d = new BallDropperLogic();
            Assert.AreEqual("{\"actuators\": [{\"id\": 1, \"state\": \"CLOSED\"}, {\"id\": 2, \"state\": \"CLOSED\"}, " +
                "{\"id\": 3, \"state\": \"CLOSED\"}], \"next_to_drop\": 0, \"balls_remaining\": 3}", d.StatusJson(),
                "loaded at the start, spelled as the team node's json.dumps");
            int id = 0;
            Assert.IsNull(d.Begin(BallDropperLogic.Op.Drop, ref id), "accepted: the reply waits for the travel");
            Assert.AreEqual(1, id, "actuator 1 (the top) drops first");
            Assert.AreEqual(DropperActuatorState.TRANSITIONING_OPEN, d.Actuators[0]);
            int other = 2;
            Assert.AreEqual((false, "Rejected: an actuator is currently transitioning."), d.Begin(BallDropperLogic.Op.Close, ref other));
            Assert.AreEqual((true, "Ball 1 dropped via actuator 1."), d.Finish(BallDropperLogic.Op.Drop, id));
            for (int n = 2; n <= 3; n++) {
                id = 0;
                Assert.IsNull(d.Begin(BallDropperLogic.Op.Drop, ref id));
                Assert.AreEqual(n, id, "then 2, then 3");
                Assert.AreEqual((true, $"Ball {n} dropped via actuator {n}."), d.Finish(BallDropperLogic.Op.Drop, id));
            }
            id = 0;
            Assert.AreEqual((false, "Rejected: no balls remaining."), d.Begin(BallDropperLogic.Op.Drop, ref id));
            Assert.AreEqual(0, d.BallsRemaining);

            id = 1;
            Assert.AreEqual((true, "Actuator 1 is already open."), d.Begin(BallDropperLogic.Op.Open, ref id));
            id = 4;
            Assert.AreEqual((false, "Rejected: invalid actuator ID 4."), d.Begin(BallDropperLogic.Op.Close, ref id));
            id = 1;
            Assert.IsNull(d.Begin(BallDropperLogic.Op.Close, ref id));
            Assert.AreEqual((true, "Actuator 1 closed."), d.Finish(BallDropperLogic.Op.Close, id));
            Assert.AreEqual((false, "Rejected: actuator 1 is already closed."), d.Begin(BallDropperLogic.Op.Close, ref id));

            Assert.AreEqual((true, "Ball dropper marked as fully loaded (drop counter reset)."), d.MarkLoaded());
            id = 0;
            Assert.IsNull(d.Begin(BallDropperLogic.Op.Drop, ref id), "actuator 1 is closed again");
            d.Finish(BallDropperLogic.Op.Drop, id);
            id = 0;
            Assert.AreEqual((false, "Rejected: actuator 2 is not closed (state=OPEN)."), d.Begin(BallDropperLogic.Op.Drop, ref id),
                "only actuator 1 was reloaded");
        }

        [Test]
        public void ADropTakesTheActuatorsTravelThenRollsTheBallOutOfTheTube() {
            GameObject boat = Make("boat");
            boat.transform.SetPositionAndRotation(new Vector3(1f, 0.2f, -2f), Quaternion.Euler(0f, 30f, 0f));
            var dropper = boat.AddComponent<BallDropper>();
            DropperSettings cad = DropperSettings.Cad();
            dropper.Configure(boat.transform, cad);
            var statuses = new List<string>();
            dropper.StatusChanged += statuses.Add;
            var released = new List<PayloadBall>();
            dropper.Released += released.Add;

            Task<TriggerResponse> reply = dropper.Request(BallDropperLogic.Op.Drop, 0);
            Assert.IsFalse(reply.IsCompleted, "replies after the travel, as the team node's service blocks");
            StringAssert.Contains("\"id\": 1, \"state\": \"TRANSITIONING_OPEN\"", statuses[statuses.Count - 1]);
            dropper.Advance(0.5f);
            Assert.IsFalse(reply.IsCompleted, "half way");
            dropper.Advance(0.51f);
            Assert.IsTrue(reply.IsCompleted, "1.0 s of travel");
            Assert.IsTrue(reply.Result.success);
            Assert.AreEqual("Ball 1 dropped via actuator 1.", reply.Result.message);
            StringAssert.Contains("\"next_to_drop\": 1, \"balls_remaining\": 2", statuses[statuses.Count - 1]);
            Assert.AreEqual(0, released.Count, "still rolling down the tube");

            // a hollow ball rolling 0.175 m down 45 degrees: a = 9.81 sin 45 / (5/3) = 4.16 m/s^2, so 1.21 m/s
            Assert.AreEqual(4.16f, dropper.RollAcceleration, 0.01f);
            Assert.AreEqual(1.21f, dropper.ExitSpeed(1), 0.01f);
            Assert.AreEqual(0.61f, dropper.ExitSpeed(3), 0.01f);
            dropper.Advance(dropper.RollTime(1) + 0.001f);
            Assert.AreEqual(1, released.Count);
            PayloadBall ball = released[0];
            AssertNear(PayloadGeometry.MountWorld(boat.transform.position, boat.transform.rotation, cad.ExitRos),
                ball.transform.position, "leaves at the tube's lower end");
            Vector3 v = ball.Body.linearVelocity;
            Assert.AreEqual(dropper.ExitSpeed(1), v.magnitude, 1e-3f);
            Assert.AreEqual(-45f, Mathf.Asin(v.y / v.magnitude) * Mathf.Rad2Deg, 0.1f, "down the 45 degree tube");
            Vector3 bow = RoboBoatRosFrame.Rotation(boat.transform.rotation) * Vector3.forward;
            Assert.AreEqual(1f, Vector3.Dot(new Vector3(v.x, 0f, v.z).normalized, bow), 1e-4f, "straight over the bow");

            Task<TriggerResponse> pin = dropper.Pin(1.0);
            Assert.IsNotNull(pin, "a rising edge on the tether pin is a drop_ball");
            Assert.IsNull(dropper.Pin(1.0), "held high: no edge");
            dropper.Advance(1.01f);
            Assert.AreEqual("Ball 2 dropped via actuator 2.", pin.Result.message);
        }

        [Test]
        public void ClosingAnActuatorLoadsItsStageAndOpeningOneReleasesItsBall() {
            GameObject boat = Make("boat");
            var dropper = boat.AddComponent<BallDropper>();
            dropper.Configure(boat.transform, DropperSettings.Cad());
            var released = new List<PayloadBall>();
            dropper.Released += released.Add;

            Task<TriggerResponse> open = dropper.Request(BallDropperLogic.Op.Open, 3);
            dropper.Advance(1.01f);
            Assert.AreEqual("Actuator 3 opened.", open.Result.message);
            dropper.Advance(dropper.RollTime(3) + 0.001f);
            Assert.AreEqual(1, released.Count, "opening the bottom actuator lets its ball go");
            Assert.IsFalse(dropper.Held[2]);

            Task<TriggerResponse> close = dropper.Request(BallDropperLogic.Op.Close, 3);
            dropper.Advance(1.01f);
            Assert.AreEqual("Actuator 3 closed.", close.Result.message);
            Assert.IsTrue(dropper.Held[2], "the load step: a ball goes in, the actuator closes on it");
            Assert.AreEqual(0, dropper.Logic.NextToDrop, "the counter is the team node's: only drops move it");
            Assert.AreEqual(3, dropper.Logic.BallsRemaining);
        }

        [Test]
        public void TheDropperOnTheBoatIsTheCadTube() {
            GameObject boat = Make("boat");
            boat.transform.SetPositionAndRotation(new Vector3(-3f, 0.1f, 4f), Quaternion.Euler(0f, -70f, 0f));
            var dropper = boat.AddComponent<BallDropper>();
            DropperSettings cad = DropperSettings.Cad();
            dropper.Configure(boat.transform, cad);
            Transform part = boat.transform.Find("ball_dropper_cad");
            Assert.IsNotNull(part, "the CAD part is on the boat");
            Mesh mesh = part.GetComponent<MeshFilter>().sharedMesh;
            Assert.AreEqual(1532, mesh.triangles.Length / 3, "every triangle of CAD Part 1 (5)");

            Vector3 down = dropper.DownTube, top = cad.ExitRos - down * cad.TubeLength;
            float lo = float.MaxValue, hi = float.MinValue, far = 0f;
            foreach (Vector3 local in mesh.vertices) {
                var ros = new Vector3(local.z, -local.x, local.y);
                AssertNear(PayloadGeometry.MountWorld(boat.transform.position, boat.transform.rotation, ros),
                    part.TransformPoint(local), "the part rides in the boat's body frame");
                float t = Vector3.Dot(ros - top, down);
                lo = Mathf.Min(lo, t);
                hi = Mathf.Max(hi, t);
                far = Mathf.Max(far, (ros - top - down * t).magnitude);
            }
            Assert.AreEqual(0f, lo, 1e-3f, "from the tube's top end");
            Assert.AreEqual(cad.TubeLength, hi, 1e-3f, "to its exit, 317.5 mm along the tube");
            Assert.AreEqual(0.1204f, far, 0.001f, "nothing further from the tube's axis than the actuator housing");
            Assert.IsNull(part.Find("ball_dropper_post"), "no stand-in post: it sits on the boat");
            // Its clamp collar (CAD t 0.12..0.16 m, 34 mm radius) rests on the electronics box's front top edge.
            Vector3 housing = Vector3.Cross(down, new Vector3(0f, 1f, 0f));
            Vector3 sum = Vector3.zero;
            int count = 0;
            foreach (Vector3 local in mesh.vertices) {
                var ros = new Vector3(local.z, -local.x, local.y);
                float t = Vector3.Dot(ros - top, down);
                if (t < 0.115f || t > 0.165f || Vector3.Dot(ros - top - down * t, housing) > -0.033f) continue;
                sum += ros;
                count++;
            }
            Assert.Greater(count, 0, "the clamp's underside");
            Vector3 clamp = sum / count;
            Assert.AreEqual(0.270f, clamp.x, 0.006f, "the clamp at the box's front edge");
            Assert.AreEqual(0.290f, clamp.z, 0.006f, "seated on the electronics box, not floating above it");
        }

        [Test]
        public void TheWaterGunSpraysOnlyWhileCommandedWithinItsTimeout() {
            GameObject boat = Make("boat");
            var gun = boat.AddComponent<WaterGun>();
            gun.Configure(boat.transform, PayloadFlags.WaterMount, 6.5f, 18f, 40f, 1f);
            Assert.IsFalse(gun.On);
            gun.Step(0.5f);
            Assert.AreEqual(0, gun.Droplets, "off: nothing");

            gun.Command(1.0);
            for (int i = 0; i < 25; i++) gun.Step(0.02f);   // 0.5 s at 40/s
            Assert.IsTrue(gun.On);
            Assert.AreEqual(20, gun.Droplets, 1);
            for (int i = 0; i < 30; i++) gun.Step(0.02f);   // past the 1 s timeout without a command
            Assert.IsFalse(gun.On, "timed out");
            for (int i = 0; i < 200; i++) gun.Step(0.02f);
            Assert.AreEqual(0, gun.Droplets, "every droplet falls away");

            gun.Command(1.0);
            gun.Step(0.1f);
            gun.Command(0.0);
            Assert.IsFalse(gun.On, "0 turns it off at once");
        }

        [Test]
        public void WaterReachesABoardAtTheStandoff() {
            GameObject boat = Make("boat");
            var gun = boat.AddComponent<WaterGun>();
            gun.Configure(boat.transform, PayloadFlags.WaterMount, PayloadFlags.WaterSpeed, PayloadFlags.WaterPitchDeg, 40f, 1f);
            // a 1.2 m square board facing the bow, 2.5 m ahead of the nozzle (a 3.0 m standoff from the hull centre)
            GameObject board = GameObject.CreatePrimitive(PrimitiveType.Cube);
            made.Add(board);
            Quaternion ros = RoboBoatRosFrame.Rotation(boat.transform.rotation);
            board.transform.position = ros * Vector3.forward * 3.0f + Vector3.up * 0.2f;
            board.transform.rotation = ros;
            board.transform.localScale = new Vector3(1.2f, 1.2f, 0.1f);
            UnityEngine.Physics.SyncTransforms();
            for (int i = 0; i < 100; i++) {   // 2 s, the command refreshed every 0.2 s as a sender would
                if (i % 10 == 0) gun.Command(1.0);
                gun.Step(0.02f);
            }
            Assert.Greater(gun.Landed, 30, "most of 2 s of spray lands on the board");
            Assert.AreEqual(0, gun.Hits, "a plain board is not a target");
            // (spray on a real target, a hull's PayloadReceiver, is PayloadReceiverTests.SprayOnAHullRunsItsWaterClock)
        }

        static void AssertNear(Vector3 want, Vector3 got, string what) =>
            Assert.Less((want - got).magnitude, 1e-4f, $"{what}: want {want}, got {got}");
    }
}
