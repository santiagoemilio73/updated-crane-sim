using NUnit.Framework;
using Sim.Performance;
using UnityEngine;
using UnityEngine.Rendering.HighDefinition;

namespace Sim.Tests.Performance {
    public class SimProfileTests {
        private static readonly string[] s_Tiers = { "Full", "Balanced", "Minimal" };

        private static CraneSimProfile Load(string name) {
            var profile = Resources.Load<CraneSimProfile>("SimProfiles/" + name);
            Assert.IsNotNull(profile, $"SimProfiles/{name} missing from Resources");
            return profile;
        }

        // Buoyancy queries HDRP water, so every tier must simulate it exactly like Full.
        [Test]
        public void EveryTierKeepsFullWaterPhysics() {
            var full = (HDRenderPipelineAsset)Load("Full").Pipeline;
            RenderPipelineSettings reference = full.currentPlatformRenderPipelineSettings;
            foreach (string name in s_Tiers) {
                var pipeline = Load(name).Pipeline as HDRenderPipelineAsset;
                Assert.IsNotNull(pipeline, $"{name} needs an HDRP asset");
                RenderPipelineSettings settings = pipeline.currentPlatformRenderPipelineSettings;
                Assert.IsTrue(settings.supportWater, $"{name} ({pipeline.name}) disables water");
                Assert.AreEqual(reference.waterSimulationResolution,
                    settings.waterSimulationResolution, name);
                Assert.AreEqual(reference.waterScriptInteractionsMode,
                    settings.waterScriptInteractionsMode, name);
                Assert.AreEqual(reference.waterFullCPUSimulation,
                    settings.waterFullCPUSimulation, name);
            }
        }

        // Mesa's Intel Vulkan driver draws an R11G11B10 color buffer almost white in the window (and black in
        // camera captures), so every tier keeps Full's RGBA16F buffer.
        [Test]
        public void EveryTierKeepsFullColorBufferFormat() {
            var full = (HDRenderPipelineAsset)Load("Full").Pipeline;
            var reference = full.currentPlatformRenderPipelineSettings.colorBufferFormat;
            Assert.AreEqual(RenderPipelineSettings.ColorBufferFormat.R16G16B16A16, reference);
            foreach (string name in s_Tiers) {
                var pipeline = (HDRenderPipelineAsset)Load(name).Pipeline;
                Assert.AreEqual(reference, pipeline.currentPlatformRenderPipelineSettings.colorBufferFormat,
                    $"{name} ({pipeline.name})");
            }
        }

        // A lower tier never costs more: 0 Hz means "scene value", the most expensive choice.
        [Test]
        public void TiersOnlyGetCheaper() {
            static float Rate(float hz) => hz > 0f ? hz : float.PositiveInfinity;
            for (int i = 1; i < s_Tiers.Length; i++) {
                CraneSimProfile upper = Load(s_Tiers[i - 1]);
                CraneSimProfile lower = Load(s_Tiers[i]);
                string pair = $"{s_Tiers[i]} vs {s_Tiers[i - 1]}";
                Assert.LessOrEqual(lower.FrameRateCap, upper.FrameRateCap, pair);
                Assert.LessOrEqual(lower.CameraResolutionScale, upper.CameraResolutionScale, pair);
                Assert.LessOrEqual(Rate(lower.CameraHz), Rate(upper.CameraHz), pair);
                Assert.LessOrEqual(Rate(lower.DetectionHz), Rate(upper.DetectionHz), pair);
                Assert.LessOrEqual(Rate(lower.LidarHz), Rate(upper.LidarHz), pair);
                Assert.IsTrue(lower.ReducedEffects || !upper.ReducedEffects, pair);
                Assert.IsTrue(!lower.WaterDetail || upper.WaterDetail, pair);
                Assert.IsTrue(!lower.Spectator || upper.Spectator, pair);
                Assert.LessOrEqual(lower.SpectatorRenderScale, upper.SpectatorRenderScale, pair);
                Assert.GreaterOrEqual(lower.FrameRateCap, Rate(lower.CameraHz) == float.PositiveInfinity
                    ? 0f : lower.CameraHz, $"{s_Tiers[i]} frame cap below its camera rate");
            }
        }

        // A spectator render scale below 1 only works through HDRP dynamic resolution, which must
        // stay software (Vulkan on Mesa has no hardware path) and never force a fixed size, so STP
        // never switches on and the sensor cameras (allowDynamicResolution off) are untouched.
        [Test]
        public void SpectatorScaleHasDynamicResolution() {
            foreach (string name in s_Tiers) {
                CraneSimProfile profile = Load(name);
                if (profile.SpectatorRenderScale >= 1f) continue;
                var drs = ((HDRenderPipelineAsset)profile.Pipeline).currentPlatformRenderPipelineSettings
                    .dynamicResolutionSettings;
                Assert.IsTrue(drs.enabled, $"{name} scales the spectator without dynamic resolution");
                Assert.AreEqual(UnityEngine.Rendering.DynamicResolutionType.Software, drs.dynResType, name);
                Assert.IsFalse(drs.forceResolution, name);
                Assert.LessOrEqual(drs.minPercentage, profile.SpectatorRenderScale * 100f, name);
            }
        }

        private static readonly string[] s_Auto = { "full", "balanced", "minimal" };
        private static readonly int[] s_Caps = { 60, 30, 20 };

        [TestCase("NVIDIA Corporation", "NVIDIA GeForce RTX 4070 Ti SUPER", 16376, 0)]
        [TestCase("NVIDIA Corporation", "NVIDIA GeForce GTX 1650", 4096, 1)]
        [TestCase("NVIDIA Corporation", "NVIDIA GeForce GTX 1050", 2048, 2)]
        [TestCase("Intel", "Mesa Intel(R) Iris(R) Xe Graphics (TGL GT2)", 15800, 2)]
        [TestCase("Intel", "Intel(R) Arc(TM) A770 Graphics", 16000, 0)]
        [TestCase("AMD", "AMD Radeon Graphics (RADV RENOIR)", 8192, 2)]
        [TestCase("AMD", "AMD Radeon 780M (RADV PHOENIX)", 8192, 2)]
        [TestCase("AMD", "AMD Radeon RX 6700 XT (RADV NAVI22)", 12272, 0)]
        [TestCase("Mesa", "llvmpipe (LLVM 17.0.6, 256 bits)", 0, 2)]
        public void StartTierFollowsTheGpu(string vendor, string device, int vram, int expected) {
            Assert.AreEqual(expected, CraneTierPolicy.StartTier(s_Auto, vendor, device, vram));
        }

        [Test]
        public void AFailureStepsDownAndBecomesTheCeiling() {
            CraneTierPolicy.Decision d = CraneTierPolicy.Next(0, false, 0, -1, s_Caps);
            Assert.AreEqual(1, d.Next);
            Assert.AreEqual(0, d.Ceiling);
            Assert.IsFalse(d.Settled);
            d = CraneTierPolicy.Next(2, false, 0, -1, s_Caps);
            Assert.AreEqual(2, d.Next, "the lowest tier stays");
            Assert.IsTrue(d.Settled);
        }

        [Test]
        public void HeadroomProbesOneUpButNeverIntoACeiling() {
            CraneTierPolicy.Decision d = CraneTierPolicy.Next(1, true, 95, -1, s_Caps);
            Assert.AreEqual(0, d.Next);
            Assert.IsFalse(d.Settled);
            d = CraneTierPolicy.Next(1, true, 95, 0, s_Caps);
            Assert.AreEqual(1, d.Next, "full already failed here");
            Assert.IsTrue(d.Settled);
            d = CraneTierPolicy.Next(1, true, 40, -1, s_Caps);
            Assert.AreEqual(1, d.Next, "no headroom for full's 60 fps cap");
            Assert.IsTrue(d.Settled);
            d = CraneTierPolicy.Next(0, true, 200, -1, s_Caps);
            Assert.AreEqual(0, d.Next);
            Assert.IsTrue(d.Settled);
        }
    }
}
