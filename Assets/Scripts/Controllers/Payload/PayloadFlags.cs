using System;
using System.Globalization;
using Sim.Utils.ROS;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace Sim.Controllers.Payload {
    /// <summary>
    /// RoboBoat Task 4 (supply drop) payload, opt-in with <c>--crane-payload</c>: the team's ball dropper
    /// (the CAD part, commanded like MHSeals/ball_dropper_control: <c>/ball_dropper/*</c> services and status,
    /// see <see cref="BallDropper"/>; also a drop per rising edge on <c>/pins/ball_dropper</c>) and a water gun
    /// on <c>/pins/water_gun</c> (std_msgs/Float64, a switch's 0/1, as the boat's pin owner astro_dock tether).
    /// With the flag, the course also gives every supply-drop hull a receiver that logs what reaches it to
    /// states.jsonl, which the referee reads. Without it nothing changes.
    /// Mounts are in the boat's ROS body frame (x forward, y left, z up, metres from the body origin).
    /// </summary>
    public static class PayloadFlags {
        public const string Flag = "--crane-payload";

        /// <summary>True when the run has the payload fitted (the flag); tests may set it.</summary>
        public static bool Enabled { get; set; }

        public static string BallTopic = "/pins/ball_dropper";
        public static string WaterTopic = "/pins/water_gun";
        public static DropperSettings Dropper = DropperSettings.Cad();
        // A 3.0 m standoff: about 2.5 m from the nozzle to the target.
        public static Vector3 WaterMount = new Vector3(0.50f, 0f, 0.35f);
        public static float WaterSpeed = 6.5f;          // m/s at the nozzle
        public static float WaterPitchDeg = 18f;
        public static float WaterRate = 40f;            // droplets per second
        public static float WaterTimeoutS = 1f;         // safe (off) after this long without a command, as tether's timeout=1.0

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
        private static void Initialize() {
            string[] args = System.Environment.GetCommandLineArgs();
            Enabled = Array.IndexOf(args, Flag) >= 0;
            if (!Enabled) return;
            Read(args);
            SceneManager.sceneLoaded += OnSceneLoaded;
        }

        /// <summary>The optional settings: --crane-ball-topic T (the pin alias; "none" turns it off),
        /// --crane-dropper-exit x,y,z (the tube's lower end, ROS body frame), --crane-dropper-pitch DEG,
        /// --crane-water-topic T, --crane-water-speed V, --crane-water-pitch DEG, --crane-water-mount x,y,z.</summary>
        internal static void Read(string[] args) {
            BallTopic = ReadString(args, "--crane-ball-topic", BallTopic);
            if (BallTopic == "none") BallTopic = null;
            Dropper = DropperSettings.Cad();
            Dropper.ExitRos = ReadVector(args, "--crane-dropper-exit", Dropper.ExitRos);
            Dropper.PitchDeg = ReadFloat(args, "--crane-dropper-pitch", Dropper.PitchDeg);
            WaterTopic = ReadString(args, "--crane-water-topic", WaterTopic);
            WaterSpeed = ReadFloat(args, "--crane-water-speed", WaterSpeed);
            WaterPitchDeg = ReadFloat(args, "--crane-water-pitch", WaterPitchDeg);
            WaterMount = ReadVector(args, "--crane-water-mount", WaterMount);
        }

        private static void OnSceneLoaded(Scene scene, LoadSceneMode mode) {
            Transform body = RoboBoatStartReset.FindBoatBody();
            if (body == null) {
                Debug.LogWarning($"CRANE_PAYLOAD_UNAVAILABLE scene={scene.name} reason=no-enabled-omni-x-controller");
                return;
            }
            GameObject boat = body.gameObject;
            BallDropper dropper = boat.GetComponent<BallDropper>() ?? boat.AddComponent<BallDropper>();
            dropper.Configure(body, Dropper);
            WaterGun gun = boat.GetComponent<WaterGun>() ?? boat.AddComponent<WaterGun>();
            gun.Configure(body, WaterMount, WaterSpeed, WaterPitchDeg, WaterRate, WaterTimeoutS);
            if (!ROSPublisher.TransportSuppressed) {
                dropper.Connect(BallTopic);
                gun.Subscribe(WaterTopic);
            }
            Debug.Log(string.Format(CultureInfo.InvariantCulture,
                "CRANE_PAYLOAD_FITTED dropper=cad services={0}* status={1} pin={2} exit={3:F3},{4:F3},{5:F3} " +
                "pitch={6} water_topic={7} water_speed={8} water_pitch={9}", BallDropper.ServicePrefix,
                BallDropper.StatusTopic, BallTopic ?? "none", Dropper.ExitRos.x, Dropper.ExitRos.y, Dropper.ExitRos.z,
                Dropper.PitchDeg, WaterTopic, WaterSpeed, WaterPitchDeg));
        }

        private static string ReadString(string[] args, string key, string fallback) {
            int index = Array.IndexOf(args, key);
            return index >= 0 && index + 1 < args.Length && !args[index + 1].StartsWith("--")
                ? args[index + 1] : fallback;
        }

        private static float ReadFloat(string[] args, string key, float fallback) =>
            float.TryParse(ReadString(args, key, null), NumberStyles.Float, CultureInfo.InvariantCulture,
                out float value) ? value : fallback;

        internal static Vector3 ReadVector(string[] args, string key, Vector3 fallback) {
            string raw = ReadString(args, key, null);
            if (raw == null) return fallback;
            string[] parts = raw.Split(',');
            if (parts.Length != 3) return fallback;
            var v = new float[3];
            for (int i = 0; i < 3; i++)
                if (!float.TryParse(parts[i].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out v[i]))
                    return fallback;
            return new Vector3(v[0], v[1], v[2]);
        }
    }

    /// <summary>A course object the water gun's droplets can land on (the supply-drop hull receivers).</summary>
    public interface IWaterTarget {
        void WaterHit();
    }

    /// <summary>Shared geometry: the boat's ROS body frame in Unity, and launch states.</summary>
    public static class PayloadGeometry {
        /// <summary>A mount in the ROS body frame (x forward, y left, z up) as a world point.</summary>
        public static Vector3 MountWorld(Vector3 bodyPosition, Quaternion bodyRotation, Vector3 mountRos) =>
            bodyPosition + RoboBoatRosFrame.Rotation(bodyRotation) * new Vector3(-mountRos.y, mountRos.z, mountRos.x);

        /// <summary>World velocity of a payload leaving the mount at <paramref name="speed"/>, pitched up from the
        /// bow by <paramref name="pitchDeg"/>, plus the boat's own velocity (it carries the payload).</summary>
        public static Vector3 LaunchVelocity(Quaternion bodyRotation, float speed, float pitchDeg, Vector3 carrier) {
            float pitch = pitchDeg * Mathf.Deg2Rad;
            Vector3 local = new Vector3(0f, Mathf.Sin(pitch), Mathf.Cos(pitch)) * speed;  // bow is +z in the ROS-aligned frame
            return RoboBoatRosFrame.Rotation(bodyRotation) * local + carrier;
        }

        /// <summary>Horizontal distance a drag-free payload travels before it is <paramref name="drop"/> metres below
        /// its launch height (negative: above it, on the way down); NaN when it never gets that low.</summary>
        public static float Range(float speed, float pitchDeg, float drop, float gravity = 9.81f) {
            float pitch = pitchDeg * Mathf.Deg2Rad;
            float vy = speed * Mathf.Sin(pitch), vx = speed * Mathf.Cos(pitch);
            float disc = vy * vy + 2f * gravity * drop;
            if (disc < 0f) return float.NaN;
            float t = (vy + Mathf.Sqrt(disc)) / gravity;
            return vx * t;
        }

        /// <summary>The velocity of the boat body, from its articulation or rigidbody.</summary>
        public static Vector3 BodyVelocity(Transform body) {
            if (body == null) return Vector3.zero;
            ArticulationBody articulation = body.GetComponent<ArticulationBody>();
            if (articulation != null) return articulation.linearVelocity;
            Rigidbody rigidbody = body.GetComponent<Rigidbody>();
            return rigidbody != null ? rigidbody.linearVelocity : Vector3.zero;
        }
    }
}
