using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using System.Threading.Tasks;
using RosMessageTypes.Std;
using Sim.Utils.Performance;
using Sim.Utils.ROS;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Sim.Controllers.Payload {
    /// <summary>The state of one dropper actuator, spelled as the team's ball_dropper_control spells it.</summary>
    public enum DropperActuatorState { OPEN, CLOSED, TRANSITIONING_OPEN, TRANSITIONING_CLOSED }

    /// <summary>
    /// The rules of the team's 3-actuator ball dropper (MHSeals/ball_dropper_control, ball_dropper.py), with the
    /// same checks and the same reply messages, so a client written against the sim behaves the same on the boat.
    /// Layout top to bottom: actuator 1, 2, 3; drop order 1, 2, 3. An accepted command starts the actuator's travel
    /// (<see cref="Begin"/>); <see cref="Finish"/> ends it and gives the reply. No ROS and no physics here.
    /// </summary>
    public sealed class BallDropperLogic {
        public const int NumActuators = 3;
        public enum Op { Drop, Open, Close }

        public readonly DropperActuatorState[] Actuators = new DropperActuatorState[NumActuators];
        public int NextToDrop { get; private set; }
        public int BallsRemaining => NumActuators - NextToDrop;
        public bool AnyTransitioning {
            get {
                foreach (DropperActuatorState s in Actuators)
                    if (s == DropperActuatorState.TRANSITIONING_OPEN || s == DropperActuatorState.TRANSITIONING_CLOSED) return true;
                return false;
            }
        }

        public BallDropperLogic() => Loaded();

        /// <summary>The state after the team's load sequence (load_dropper.py): all three closed, counter at 0.</summary>
        public void Loaded() {
            for (int i = 0; i < NumActuators; i++) Actuators[i] = DropperActuatorState.CLOSED;
            NextToDrop = 0;
        }

        /// <summary>Check a command and, when accepted, start the actuator's travel. Returns null when accepted
        /// (the reply comes from <see cref="Finish"/>), or the immediate reply: a rejection, or a no-op success.
        /// <paramref name="id"/> is the 1-based actuator (for Drop: the one that will open).</summary>
        public (bool ok, string message)? Begin(Op op, ref int id) {
            if (AnyTransitioning) return (false, "Rejected: an actuator is currently transitioning.");
            if (op == Op.Drop) {
                if (NextToDrop >= NumActuators) return (false, "Rejected: no balls remaining.");
                id = NextToDrop + 1;
                DropperActuatorState s = Actuators[NextToDrop];
                if (s != DropperActuatorState.CLOSED)
                    return (false, $"Rejected: actuator {id} is not closed (state={s}).");
                Actuators[NextToDrop] = DropperActuatorState.TRANSITIONING_OPEN;
                return null;
            }
            if (id < 1 || id > NumActuators) return (false, $"Rejected: invalid actuator ID {id}.");
            DropperActuatorState state = Actuators[id - 1];
            if (op == Op.Open) {
                if (state == DropperActuatorState.OPEN) return (true, $"Actuator {id} is already open.");
                Actuators[id - 1] = DropperActuatorState.TRANSITIONING_OPEN;
                return null;
            }
            if (state == DropperActuatorState.CLOSED) return (false, $"Rejected: actuator {id} is already closed.");
            Actuators[id - 1] = DropperActuatorState.TRANSITIONING_CLOSED;
            return null;
        }

        /// <summary>The actuator reached its limit switch: settle its state and give the reply.</summary>
        public (bool ok, string message) Finish(Op op, int id) {
            switch (op) {
                case Op.Drop:
                    Actuators[id - 1] = DropperActuatorState.OPEN;
                    NextToDrop++;
                    return (true, $"Ball {NextToDrop} dropped via actuator {id}.");
                case Op.Open:
                    Actuators[id - 1] = DropperActuatorState.OPEN;
                    return (true, $"Actuator {id} opened.");
                default:
                    Actuators[id - 1] = DropperActuatorState.CLOSED;
                    return (true, $"Actuator {id} closed.");
            }
        }

        public (bool ok, string message) MarkLoaded() {
            NextToDrop = 0;
            return (true, "Ball dropper marked as fully loaded (drop counter reset).");
        }

        /// <summary>The status JSON, byte for byte as the team node's json.dumps(status_dict()).</summary>
        public string StatusJson() {
            var sb = new StringBuilder("{\"actuators\": [");
            for (int i = 0; i < NumActuators; i++) {
                if (i > 0) sb.Append(", ");
                sb.Append("{\"id\": ").Append(i + 1).Append(", \"state\": \"").Append(Actuators[i]).Append("\"}");
            }
            sb.Append("], \"next_to_drop\": ").Append(NextToDrop)
              .Append(", \"balls_remaining\": ").Append(BallsRemaining).Append('}');
            return sb.ToString();
        }
    }

    /// <summary>
    /// The team's ball dropper on the simulated boat (RoboBoat Task 4, racquetball delivery), opt-in with
    /// <c>--crane-payload</c>.
    /// <para>Shape, from the team CAD (Final Boat Assembly, part "Part 1 (5)", the same tube as Liam's
    /// blastoise ball_dropper mesh): a 60 mm tube 317 mm long with the actuator housing on top, pitched 45 degrees
    /// down toward the bow. Racquetballs (57.15 mm, 40 g) sit at three stages up the tube, one per linear actuator
    /// (top to bottom 1, 2, 3). Opening an actuator releases its ball, which rolls down the tube (a hollow sphere:
    /// a = g sin(pitch) / (1 + 2/3)) and leaves the lower end as a rigidbody, carried at the boat's velocity.</para>
    /// <para>Control, the team's node (MHSeals/ball_dropper_control) one for one: std_srvs/Trigger services
    /// <c>/ball_dropper/drop_ball</c>, <c>/ball_dropper/open_actuator_N</c>, <c>/ball_dropper/close_actuator_N</c>
    /// (N = 1..3), <c>/ball_dropper/mark_loaded</c>, each replying after the actuator's 1.0 s travel, and
    /// std_msgs/String JSON on <c>/ball_dropper/status</c> at every change and once a second. Closing an actuator
    /// in the sim also loads a ball at its stage (the operator's step in load_dropper.py). A rising edge on
    /// <c>/pins/ball_dropper</c> (std_msgs/Float64 0/1, the tether pin) is the same as drop_ball.</para>
    /// <para>Every run starts loaded (3 balls, all closed). Episode resets reload it and clear released balls.</para>
    /// </summary>
    public sealed class BallDropper : MonoBehaviour, ICraneEpisodeResettable {
        public const string ServicePrefix = "/ball_dropper/";
        public const string StatusTopic = "/ball_dropper/status";
        public const float HollowSphereFactor = 1f + 2f / 3f;  // 1 + I/(m r^2) for a thin-walled ball

        public readonly BallDropperLogic Logic = new BallDropperLogic();
        public DropperSettings Settings { get; private set; } = DropperSettings.Cad();
        public int ResetPriority => 0;
        /// <summary>Balls held at each stage (index 0 = actuator 1, the top).</summary>
        public readonly bool[] Held = { true, true, true };

        /// <summary>Raised for each ball leaving the tube (tests and logs).</summary>
        public event Action<PayloadBall> Released;
        /// <summary>Raised with each status JSON (tests); also published on ROS when connected.</summary>
        public event Action<string> StatusChanged;

        Transform body;
        Collider[] boatColliders = Array.Empty<Collider>();
        readonly List<PayloadBall> released = new List<PayloadBall>();
        readonly List<(int stage, float wait)> rolling = new List<(int, float)>();
        GameObject visual;
        ROSConnection ros;
        bool pinHigh;
        float statusClock;

        sealed class Pending {
            public BallDropperLogic.Op Op;
            public int Id;
            public float Remaining;
            public TaskCompletionSource<TriggerResponse> Reply;
        }
        Pending pending;

        public void Configure(Transform boatBody, DropperSettings settings) {
            body = boatBody != null ? boatBody : transform;
            Settings = settings;
            boatColliders = body.GetComponentsInChildren<Collider>(true);
            ReloadState();
            BuildVisual();
        }

        // ------------------------------------------------------------------ geometry (ROS body frame: x bow, y port, z up)

        /// <summary>Unit vector down the tube, toward its lower (exit) end.</summary>
        public Vector3 DownTube => new Vector3(Mathf.Cos(Settings.PitchDeg * Mathf.Deg2Rad), 0f,
            -Mathf.Sin(Settings.PitchDeg * Mathf.Deg2Rad));

        /// <summary>The centre of the ball held by actuator <paramref name="id"/> (1..3), in the body frame.</summary>
        public Vector3 StageRos(int id) => Settings.ExitRos - DownTube * Settings.StageFromExit[id - 1];

        /// <summary>Speed at the exit of a ball rolling from rest at stage <paramref name="id"/>.</summary>
        public float ExitSpeed(int id) => Mathf.Sqrt(2f * RollAcceleration * Settings.StageFromExit[id - 1]);
        public float RollTime(int id) => Mathf.Sqrt(2f * Settings.StageFromExit[id - 1] / RollAcceleration);
        public float RollAcceleration => 9.81f * Mathf.Sin(Settings.PitchDeg * Mathf.Deg2Rad) / HollowSphereFactor;

        static Vector3 RosToUnityLocal(Vector3 ros) => new Vector3(-ros.y, ros.z, ros.x);

        // ------------------------------------------------------------------ ROS

        /// <summary>Serve the team node's interface on ROS from this component's Start: the ROS connection and
        /// the message registry are ready only then (as for ROSSubscriber and the reset service).</summary>
        public void Connect(string pinTopic) {
            connectTopic = pinTopic ?? "";
            if (started) ConnectNow();
        }

        string connectTopic;
        bool started;

        void Start() {
            started = true;
            if (connectTopic != null) ConnectNow();
        }

        void ConnectNow() {
            string pinTopic = connectTopic;
            connectTopic = null;
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<StringMsg>(StatusTopic);
            ros.ImplementService<TriggerRequest, TriggerResponse>(ServicePrefix + "drop_ball", _ => Request(BallDropperLogic.Op.Drop, 0));
            for (int i = 1; i <= BallDropperLogic.NumActuators; i++) {
                int id = i;
                ros.ImplementService<TriggerRequest, TriggerResponse>(ServicePrefix + $"open_actuator_{id}", _ => Request(BallDropperLogic.Op.Open, id));
                ros.ImplementService<TriggerRequest, TriggerResponse>(ServicePrefix + $"close_actuator_{id}", _ => Request(BallDropperLogic.Op.Close, id));
            }
            ros.ImplementService<TriggerRequest, TriggerResponse>(ServicePrefix + "mark_loaded", _ => {
                var (ok, message) = Logic.MarkLoaded();
                PublishStatus();
                Debug.Log($"CRANE_PAYLOAD_DROPPER mark_loaded: {message}");
                return Task.FromResult(new TriggerResponse(ok, message));
            });
            if (!string.IsNullOrEmpty(pinTopic)) {
                ROSSubscriber subscriber = gameObject.AddComponent<ROSSubscriber>();
                subscriber.Initialize<Float64Msg>(pinTopic, message => Pin(message.data));
            }
            PublishStatus();
        }

        /// <summary>A service call: replies at once when rejected, else after the actuator's travel.</summary>
        public Task<TriggerResponse> Request(BallDropperLogic.Op op, int id) {
            var reply = new TaskCompletionSource<TriggerResponse>();
            var immediate = Logic.Begin(op, ref id);
            if (immediate.HasValue) {
                Debug.Log($"CRANE_PAYLOAD_DROPPER {Name(op, id)}: {immediate.Value.message}");
                reply.SetResult(new TriggerResponse(immediate.Value.ok, immediate.Value.message));
                return reply.Task;
            }
            pending = new Pending { Op = op, Id = id, Remaining = Settings.TravelS, Reply = reply };
            PublishStatus();
            return reply.Task;
        }

        /// <summary>The tether pin's new value: a rising edge (to 0.5 or more) is a drop_ball.</summary>
        public Task<TriggerResponse> Pin(double value) {
            bool on = value >= 0.5, rising = on && !pinHigh;
            pinHigh = on;
            return rising ? Request(BallDropperLogic.Op.Drop, 0) : null;
        }

        static string Name(BallDropperLogic.Op op, int id) =>
            op == BallDropperLogic.Op.Drop ? "drop_ball" : op == BallDropperLogic.Op.Open ? $"open_actuator_{id}" : $"close_actuator_{id}";

        void PublishStatus() {
            string json = Logic.StatusJson();
            statusClock = 0f;
            StatusChanged?.Invoke(json);
            if (ros != null) ros.Publish(StatusTopic, new StringMsg(json));
        }

        // ------------------------------------------------------------------ time and physics

        void FixedUpdate() => Advance(Time.fixedDeltaTime);

        /// <summary>Move the actuator travel, the rolling balls and the 1 Hz status on by <paramref name="dt"/> s.</summary>
        public void Advance(float dt) {
            // balls already rolling first: one released in this step rolls only for the part after its travel
            for (int i = rolling.Count - 1; i >= 0; i--) {
                var (stage, wait) = rolling[i];
                wait -= dt;
                if (wait > 0f) { rolling[i] = (stage, wait); continue; }
                rolling.RemoveAt(i);
                Leave(stage);
            }
            if (pending != null) {
                pending.Remaining -= dt;
                if (pending.Remaining <= 0f) {
                    Pending p = pending;
                    pending = null;
                    var (ok, message) = Logic.Finish(p.Op, p.Id);
                    int stage = p.Id - 1;
                    if (p.Op == BallDropperLogic.Op.Close) {
                        if (Settings.LoadOnClose) Held[stage] = true;
                    } else if (Held[stage]) {
                        Held[stage] = false;
                        rolling.Add((p.Id, RollTime(p.Id) + p.Remaining));  // Remaining <= 0: the overshoot
                    }
                    Debug.Log($"CRANE_PAYLOAD_DROPPER {Name(p.Op, p.Id)}: {message}");
                    PublishStatus();
                    p.Reply.TrySetResult(new TriggerResponse(ok, message));
                }
            }
            statusClock += dt;
            if (statusClock >= 1f) PublishStatus();
        }

        /// <summary>The ball from stage <paramref name="id"/> leaves the tube's lower end at its rolled speed.</summary>
        PayloadBall Leave(int id) {
            Transform b = body != null ? body : transform;
            Quaternion frame = RoboBoatRosFrame.Rotation(b.rotation);
            Vector3 at = PayloadGeometry.MountWorld(b.position, b.rotation, Settings.ExitRos);
            Vector3 velocity = frame * RosToUnityLocal(DownTube) * ExitSpeed(id) + PayloadGeometry.BodyVelocity(b);
            PayloadBall ball = PayloadBall.Spawn(at, velocity, boatColliders, b.position.y - 1f);
            released.Add(ball);
            Debug.Log(string.Format(CultureInfo.InvariantCulture,
                "CRANE_PAYLOAD_BALL_RELEASED actuator={0} speed={1:F2} remaining={2}", id, ExitSpeed(id), Logic.BallsRemaining));
            Released?.Invoke(ball);
            return ball;
        }

        // ------------------------------------------------------------------ the CAD part on the boat

        void BuildVisual() {
            if (visual != null) DestroyImmediate(visual);
            TextAsset cad = Resources.Load<TextAsset>(DropperSettings.CadResource);
            if (cad == null) {
                Debug.LogWarning($"CRANE_PAYLOAD_DROPPER no CAD mesh at Resources/{DropperSettings.CadResource}");
                return;
            }
            Transform b = body != null ? body : transform;
            Vector3 top = Settings.ExitRos - DownTube * Settings.TubeLength;
            // CAD frame of the part: x along the tube from its top end (0) to its exit (TubeLength), tube axis on
            // y = z = 0, housing toward +z. Body frame: x down the tube, y port, z = x cross y (the housing side, up
            // and forward). Then into Unity's local axes, a reflection, so the STL winding is kept.
            Vector3 down = DownTube, port = new Vector3(0f, 1f, 0f), housing = Vector3.Cross(down, port);
            Mesh mesh = StlMesh.Parse(cad.bytes,
                p => RosToUnityLocal(top + down * p.x + port * p.y + housing * p.z),
                handednessFlip: true, name: "ball_dropper_cad");
            visual = new GameObject("ball_dropper_cad");
            visual.transform.SetParent(b, false);
            visual.transform.SetPositionAndRotation(b.position, RoboBoatRosFrame.Rotation(b.rotation));
            Vector3 s = b.lossyScale;
            visual.transform.localScale = new Vector3(1f / Safe(s.x), 1f / Safe(s.y), 1f / Safe(s.z));
            visual.AddComponent<MeshFilter>().sharedMesh = mesh;
            MeshRenderer renderer = visual.AddComponent<MeshRenderer>();
            GameObject probe = GameObject.CreatePrimitive(PrimitiveType.Cube);
            renderer.sharedMaterial = probe.GetComponent<Renderer>().sharedMaterial;
            DestroyImmediate(probe);
            var block = new MaterialPropertyBlock();
            block.SetColor("_BaseColor", Settings.Colour);
            block.SetColor("_Color", Settings.Colour);
            renderer.SetPropertyBlock(block);
        }

        static float Safe(float v) => Mathf.Abs(v) < 1e-6f ? 1f : v;

        // ------------------------------------------------------------------ episodes

        void ReloadState() {
            Logic.Loaded();
            for (int i = 0; i < Held.Length; i++) Held[i] = true;
            rolling.Clear();
            pending?.Reply.TrySetResult(new TriggerResponse(false, "Rejected: the episode was reset."));
            pending = null;
            pinHigh = false;
        }

        public void CaptureEpisodeInitialState() { }

        public void ResetEpisode(in CraneEpisodeResetContext context, CraneEpisodeResetPhase phase) {
            if (phase != CraneEpisodeResetPhase.BeforePhysics) return;
            foreach (PayloadBall ball in released)
                if (ball != null) Destroy(ball.gameObject);
            released.Clear();
            ReloadState();
            PublishStatus();
        }

        void OnDestroy() {
            if (visual != null) Destroy(visual);
        }
    }

    /// <summary>Where the dropper sits and how it moves. Defaults: the team CAD part and the team node.</summary>
    public struct DropperSettings {
        public const string CadResource = "Payload/ball_dropper_cad";  // the CAD STL, "Part 1 (5)"

        /// <summary>Centre of the tube's lower (exit) end, in the boat's ROS body frame (x bow, y port, z up), m.</summary>
        public Vector3 ExitRos;
        public float PitchDeg;          // the tube's slope, down toward the bow
        public float TubeLength;        // m, along the tube (CAD: 0.3175, 12.5 in)
        public float[] StageFromExit;   // m from the exit to each held ball's centre, actuators 1..3 (top to bottom)
        public float TravelS;           // an actuator's full travel (ball_dropper_control ACTUATOR_TRAVEL_TIME)
        public bool LoadOnClose;        // closing an actuator in the sim also puts a ball at its stage
        public Color Colour;

        public static DropperSettings Cad() => new DropperSettings {
            // Seated on the boat by the CAD's own mount: the clamp collar with side tabs 140 mm down the tube
            // (radius 34 mm over the 30 mm tube) rests on the electronics box's front top edge (x 0.270,
            // z 0.290), port of the camera (y 0.15: clear of the camera at |y| < 0.087 and the port hull at
            // y 0.213), and the tube slopes 45 deg forward over the bow gap. The export has no placement on the
            // boat; this puts the CAD's mount on the nearest frame surface. --crane-dropper-exit overrides it.
            ExitRos = new Vector3(0.4186f, 0.15f, 0.1886f),
            PitchDeg = 45f,
            TubeLength = 0.3175f,
            // three 57.15 mm balls nose to tail with 8 mm between pins, the lowest 45 mm up from the exit
            StageFromExit = new[] { 0.175f, 0.110f, 0.045f },
            TravelS = 1.0f,
            LoadOnClose = true,
            Colour = new Color(0.12f, 0.12f, 0.13f),
        };
    }
}
