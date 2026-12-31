using System.Diagnostics;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Threading;
using DS4Windows;
using DS4Windows.InputDevices;

namespace DS4WindowsTests;

[TestClass]
[DoNotParallelize]
public class DualSenseRumbleOrderingTests
{
    [TestMethod]
    public void LowFrequencyPcmReachesTheLeftHeavyMotor()
    {
        WithRecordingDs4((output, device) =>
        {
            foreach (byte[] feedback in BuildToneFrames(60.0, 18))
            {
                ApplyFeedback(output, feedback);
            }

            Assert.IsTrue(device.RumbleCalls > 0, "The PCM frame did not reach the physical rumble path.");
            Assert.IsTrue(device.LastLeftHeavySlow > device.LastRightLightFast,
                $"Low-frequency PCM was routed weaker to the heavy motor ({device.LastLeftHeavySlow}) " +
                $"than to the light motor ({device.LastRightLightFast}).");
        });
    }

    [TestMethod]
    public void HighFrequencyPcmReachesTheRightLightMotor()
    {
        WithRecordingDs4((output, device) =>
        {
            foreach (byte[] feedback in BuildToneFrames(750.0, 18))
            {
                ApplyFeedback(output, feedback);
            }

            Assert.IsTrue(device.RumbleCalls > 0, "The PCM frame did not reach the physical rumble path.");
            Assert.IsTrue(device.LastRightLightFast > device.LastLeftHeavySlow,
                $"High-frequency PCM was routed weaker to the light motor ({device.LastRightLightFast}) " +
                $"than to the heavy motor ({device.LastLeftHeavySlow}).");
        });
    }

    [TestMethod]
    public void ExpiredPcmRumbleStopsWithoutDroppingCompatibilityRumble()
    {
        WithRecordingDs4((output, device) =>
        {
            foreach (byte[] feedback in BuildToneFrames(750.0, 18,
                         lightFast: 33, heavySlow: 22))
            {
                ApplyFeedback(output, feedback);
            }

            Assert.IsTrue(device.RumbleCalls > 0, "The PCM frame did not reach the physical rumble path.");
            Assert.IsTrue(device.LastRightLightFast > 33,
                "The test setup did not create a PCM contribution above the compatibility floor.");
            RetirePcmRumble(output, force: true);

            Assert.AreEqual((byte)33, device.LastRightLightFast,
                "Expiry dropped the compatibility light-motor command.");
            Assert.AreEqual((byte)22, device.LastLeftHeavySlow,
                "Expiry dropped the compatibility heavy-motor command.");
        });
    }

    [TestMethod]
    public void RepeatedPcmEffectIsNotSuppressedAfterExpiry()
    {
        WithRecordingDs4((output, device) =>
        {
            byte[] effect = BuildToneFrames(750.0, 1)[0];
            ApplyFeedback(output, effect);
            Assert.IsTrue(device.LastRightLightFast > 0,
                "The single-frame test effect did not produce light-motor rumble.");
            int callsBeforeExpiry = device.RumbleCalls;

            RetirePcmRumble(output, force: true);
            Assert.IsTrue(device.RumbleCalls > callsBeforeExpiry,
                "Expiry did not retire the first effect.");
            Assert.AreEqual((byte)0, device.LastRightLightFast);
            int callsAfterExpiry = device.RumbleCalls;

            ApplyFeedback(output, effect);

            Assert.IsTrue(device.RumbleCalls > callsAfterExpiry,
                "The repeated effect was suppressed by stale rumble deduplication state.");
            Assert.IsTrue(device.LastRightLightFast > 0,
                "The repeated effect did not restart the light motor.");
        });
    }

    [TestMethod]
    public void ForcedRetirementStillReleasesTargetAfterSlotReplacement()
    {
        WithRecordingDs4((output, device) =>
        {
            ApplyFeedback(output, BuildToneFrames(750.0, 1)[0]);
            Assert.IsTrue(device.LastRightLightFast > 0,
                "The test setup did not start PCM rumble on the original target.");
            int callsBeforeReplacement = device.RumbleCalls;
            var replacement = new RecordingDs4();
            Program.rootHub.DS4Controllers[0] = replacement;

            RetirePcmRumble(output, force: true);

            Assert.IsTrue(device.RumbleCalls > callsBeforeReplacement,
                "Retirement was rejected merely because the controller slot had been rebound.");
            Assert.AreEqual((byte)0, device.LastRightLightFast,
                "Retirement did not release the original target.");
            Assert.AreEqual(0, replacement.RumbleCalls,
                "Retirement wrote to the replacement target.");
        });
    }

    [TestMethod]
    public void SameSlotReplacementStopsOldTargetAndBindsReplacement()
    {
        WithRecordingDs4((output, device) =>
        {
            ApplyFeedback(output, BuildToneFrames(750.0, 1)[0]);
            Assert.IsTrue(device.LastRightLightFast > 0,
                "The test setup did not start PCM rumble on the original target.");
            var replacement = new RecordingDs4();
            Program.rootHub.DS4Controllers[0] = replacement;

            output.BindPhysicalController(0);

            Assert.AreEqual((byte)0, device.LastRightLightFast,
                "The same-slot replacement did not release the original target.");
            Assert.AreEqual(0, replacement.RumbleCalls,
                "The replacement received output before a fresh feedback frame.");

            ApplyFeedback(output, BuildToneFrames(750.0, 1)[0]);

            Assert.IsTrue(replacement.RumbleCalls > 0,
                "The replacement did not receive feedback after the same-slot rebind.");
            Assert.IsTrue(replacement.LastRightLightFast > 0,
                "The replacement did not start PCM rumble after the same-slot rebind.");
        });
    }

    [TestMethod]
    public void ReaderDrivenPcmArmsAndCapsTheExpiryWait()
    {
        WithRecordingDs4((output, device) =>
        {
            var signal = (AutoResetEvent)typeof(ViiperOutDevice)
                .GetField("feedbackSpeakerSignal", PrivateInstance)!
                .GetValue(output)!;
            while (signal.WaitOne(0))
            {
            }

            ApplyFeedback(output, BuildToneFrames(750.0, 1)[0]);

            Assert.IsTrue(signal.WaitOne(0),
                "Reader-driven PCM did not wake the speaker dispatch worker.");
            int waitMilliseconds = (int)typeof(ViiperOutDevice)
                .GetMethod("GetPcmRumbleExpiryWaitMilliseconds", PrivateInstance)!
                .Invoke(output, new object[] { 100 })!;
            Assert.IsTrue(waitMilliseconds > 0 && waitMilliseconds <= 50,
                $"The empty-queue wait was not capped to the PCM deadline: {waitMilliseconds} ms.");
        });
    }

    [TestMethod]
    public void SpeakerWorkerRetiresReaderDrivenPcmWithAnEmptyQueue()
    {
        WithRecordingDs4((output, device) =>
        {
            SetField(typeof(OutputDevice), output, "connected", true);
            SetField(typeof(ViiperOutDevice), output,
                "feedbackDispatchGeneration", 1L);
            SetField(typeof(ViiperOutDevice), output,
                "feedbackDispatchStopRequested", false);
            SetField(typeof(ViiperOutDevice), output,
                "activeStreamSupportsRealtimeHaptics", true);
            ApplyFeedback(output, BuildToneFrames(750.0, 1)[0]);
            Assert.IsTrue(device.LastRightLightFast > 0,
                "The reader-driven test frame did not start rumble.");

            Exception dispatchError = null;
            Thread worker = new(() =>
            {
                try
                {
                    typeof(ViiperOutDevice).GetMethod(
                            "FeedbackSpeakerDispatchLoop", PrivateInstance)!
                        .Invoke(output, new object[] { 1L });
                }
                catch (Exception ex)
                {
                    dispatchError = ex.InnerException ?? ex;
                }
            });
            long started = Stopwatch.GetTimestamp();
            try
            {
                worker.Start();
                while (device.LastZeroRumbleTimestamp == 0 &&
                    Stopwatch.GetElapsedTime(started).TotalMilliseconds < 250)
                {
                    Thread.Sleep(1);
                }
            }
            finally
            {
                SetField(typeof(ViiperOutDevice), output,
                    "feedbackDispatchGeneration", 2L);
                var signal = (AutoResetEvent)typeof(ViiperOutDevice)
                    .GetField("feedbackSpeakerSignal", PrivateInstance)!
                    .GetValue(output)!;
                signal.Set();
                Assert.IsTrue(worker.Join(1000),
                    "The speaker dispatch worker did not stop after its generation retired.");
            }

            Assert.IsNull(dispatchError,
                $"The speaker dispatch worker failed: {dispatchError}");
            Assert.AreEqual((byte)0, device.LastRightLightFast,
                "The empty-queue speaker worker did not retire PCM rumble.");
            double expiryMilliseconds = Stopwatch.GetElapsedTime(
                device.LastNonzeroRumbleTimestamp,
                device.LastZeroRumbleTimestamp).TotalMilliseconds;
            Assert.IsTrue(expiryMilliseconds < 90.0,
                $"PCM rumble retired after {expiryMilliseconds:0.0} ms instead of near its 50 ms deadline.");
        });
    }

    private static byte[][] BuildToneFrames(double frequencyHz, int frameCount,
        byte lightFast = 0, byte heavySlow = 0)
    {
        byte[][] frames = new byte[frameCount][];
        double phase = 0.0;
        double phaseStep = 2.0 * Math.PI * frequencyHz / 3000.0;
        const int combinedCarrierOffset = 76;
        int sampleOffset = combinedCarrierOffset + 78;
        for (int frameIndex = 0; frameIndex < frameCount; frameIndex++)
        {
            byte[] feedback = new byte[ViiperOutDevice.DualSenseAtomicFeedbackLength];
            feedback[0] = lightFast;
            feedback[1] = heavySlow;
            feedback[combinedCarrierOffset] = 0x36;
            for (int sample = 0; sample < 32; sample++)
            {
                byte value = unchecked((byte)(sbyte)Math.Round(Math.Sin(phase) * 80.0));
                feedback[sampleOffset + sample * 2] = value;
                feedback[sampleOffset + sample * 2 + 1] = value;
                phase += phaseStep;
            }
            frames[frameIndex] = feedback;
        }
        return frames;
    }

    private static void ApplyFeedback(ViiperOutDevice output, byte[] feedback) =>
        typeof(ViiperOutDevice).GetMethod("ApplyFeedback", PrivateInstance)!
            .Invoke(output, new object[] { feedback, feedback.Length, 0,
                false, null, 1L });

    private static void RetirePcmRumble(ViiperOutDevice output, bool force) =>
        typeof(ViiperOutDevice).GetMethod("RetirePcmRumbleContribution", PrivateInstance)!
            .Invoke(output, new object[] { force });

    private static void WithRecordingDs4(Action<ViiperOutDevice, RecordingDs4> action)
    {
        WithHub(device =>
        {
            var output = new ViiperOutDevice(OutContType.None, ViiperVirtualDeviceType.DualSense);
            output.BindPhysicalController(0);
            action(output, device);
        });
    }

    // Hub scaffolding without an output device, for tests that construct
    // their own output type. Ported from upstream alongside the timed-rumble
    // response tests.
    private static void WithHub(Action<RecordingDs4> action)
    {
        ControlService previousHub = Program.rootHub;
        bool previousInverse = Global.InverseRumbleMotors[0];
        bool previousOutputEnabled = Global.EnableOutputDataToDS4[0];
        byte previousRumbleBoost = Global.RumbleBoost[0];
        using AudioHapticsService audio = new();
        try
        {
            var device = new RecordingDs4();
            var hub = (ControlService)RuntimeHelpers.GetUninitializedObject(typeof(ControlService));
            hub.DS4Controllers = new DS4Device[4];
            hub.DS4Controllers[0] = device;
            SetField(typeof(ControlService), hub, "audioHapticsService", audio);
            Program.rootHub = hub;
            Global.InverseRumbleMotors[0] = false;
            Global.EnableOutputDataToDS4[0] = true;
            Global.RumbleBoost[0] = 100;

            action(device);
        }
        finally
        {
            Program.rootHub = previousHub;
            Global.InverseRumbleMotors[0] = previousInverse;
            Global.EnableOutputDataToDS4[0] = previousOutputEnabled;
            Global.RumbleBoost[0] = previousRumbleBoost;
        }
    }

    private static void WithOutput(ViiperVirtualDeviceType type, Action<ViiperOutDevice, RecordingDs4> test)
    {
        WithHub(device =>
        {
            var previous = Global.RumbleResponse[0];
            byte boost = Global.RumbleBoost[0];
            var output = new ViiperOutDevice(OutContType.None, type);
            SetField(typeof(ViiperOutDevice), output, "lastInputDeviceIndex", 0);
            SetField(typeof(ViiperOutDevice), output, "connected", true);
            try
            {
                Global.RumbleBoost[0] = 100;
                // Only observe writes from these reports, never a scheduled release tick.
                lock (typeof(ViiperOutDevice).GetField("responseGate", PrivateInstance)!.GetValue(output)!)
                    test(output, device);
            }
            finally
            {
                output.RemoveFeedbacks();
                Global.RumbleResponse[0] = previous;
                Global.RumbleBoost[0] = boost;
            }
        });
    }

    private sealed class RecordingDs4()
        : DS4Device("Rumble ordering regression test", InputDeviceType.DS4, ConnectionType.BT)
    {
        public int RumbleCalls { get; private set; }
        public byte LastRightLightFast { get; private set; }
        public byte LastLeftHeavySlow { get; private set; }
        public long LastNonzeroRumbleTimestamp { get; private set; }
        public long LastZeroRumbleTimestamp { get; private set; }

        public override void setRumble(byte rightLightFastMotor, byte leftHeavySlowMotor)
        {
            RumbleCalls++;
            LastRightLightFast = rightLightFastMotor;
            LastLeftHeavySlow = leftHeavySlowMotor;
            if (rightLightFastMotor == 0 && leftHeavySlowMotor == 0)
            {
                LastZeroRumbleTimestamp = Stopwatch.GetTimestamp();
            }
            else
            {
                LastNonzeroRumbleTimestamp = Stopwatch.GetTimestamp();
            }
        }
    }


    [TestMethod]
    [DataRow(false)]
    [DataRow(true)]
    public void GameResponseShapesThenScalesOnceAndCancelsPendingRelease(bool inverse)
    {
        WithHub(device =>
        {
            var previous = Global.RumbleResponse[0];
            var boost = Global.RumbleBoost[0];
            var output = new ViiperOutDevice(OutContType.None, ViiperVirtualDeviceType.DualShock4);
            SetField(typeof(ViiperOutDevice), output, "lastInputDeviceIndex", 0);
            SetField(typeof(ViiperOutDevice), output, "connected", true);
            try
            {
                Global.RumbleResponse[0] = new RumbleResponseSettings(100, 250, 250);
                Global.RumbleBoost[0] = 150;
                Global.InverseRumbleMotors[0] = inverse;
                ApplyFeedback(output, [0, 16, 0, 0, 0, 0, 0]);
                Assert.AreEqual((byte)(inverse ? 96 : 0), device.LastRightLightFast);
                Assert.AreEqual((byte)(inverse ? 0 : 96), device.LastLeftHeavySlow);
                ApplyFeedback(output, new byte[7]);
                Assert.AreEqual(96, device.LastLeftHeavySlow + device.LastRightLightFast);
                output.RemoveFeedback(1);
                Assert.AreEqual(96, device.LastLeftHeavySlow + device.LastRightLightFast);
                output.RemoveFeedback(0);
                Assert.AreEqual(0, device.LastLeftHeavySlow + device.LastRightLightFast);
            }
            finally
            {
                output.RemoveFeedbacks();
                Global.RumbleResponse[0] = previous;
                Global.RumbleBoost[0] = boost;
            }
        });
    }

    [TestMethod]
    [DataRow("normal")]
    [DataRow("profile")]
    [DataRow("disabled")]
    [DataRow("stream")]
    public void GameResponseCannotOutliveItsOwner(string change)
    {
        WithHub(device =>
        {
            var previous = Global.RumbleResponse[0];
            var boost = Global.RumbleBoost[0];
            var output = new ViiperOutDevice(OutContType.None, ViiperVirtualDeviceType.DualShock4);
            SetField(typeof(ViiperOutDevice), output, "lastInputDeviceIndex", 0);
            SetField(typeof(ViiperOutDevice), output, "connected", true);
            try
            {
                int minimum = change == "normal" ? 30 : 250;
                Global.RumbleResponse[0] = new RumbleResponseSettings(0, minimum, minimum);
                Global.RumbleBoost[0] = 100;
                ApplyFeedback(output, [80, 40, 0, 0, 0, 0, 0]);
                ApplyFeedback(output, new byte[7]);
                Assert.IsTrue(device.LastRightLightFast > 0);
                if (change == "profile") Global.RumbleResponse[0] = RumbleResponseSettings.Off;
                if (change == "disabled") Global.EnableOutputDataToDS4[0] = false;
                if (change == "stream") SetField(typeof(ViiperOutDevice), output, "streamGeneration", 42L);
                Assert.IsTrue(SpinWait.SpinUntil(() => device.LastLeftHeavySlow + device.LastRightLightFast == 0,
                    change == "normal" ? 1500 : 400));
            }
            finally
            {
                output.RemoveFeedbacks();
                Global.RumbleResponse[0] = previous;
                Global.RumbleBoost[0] = boost;
            }
        });
    }

    [TestMethod]
    [DataRow(ViiperVirtualDeviceType.Xbox360)]
    [DataRow(ViiperVirtualDeviceType.DualShock3)]
    [DataRow(ViiperVirtualDeviceType.DualShock4)]
    [DataRow(ViiperVirtualDeviceType.DualSense)]
    [DataRow(ViiperVirtualDeviceType.DualSenseEdge)]
    [DataRow(ViiperVirtualDeviceType.GameCube)]
    public void DefaultMotorFeedbackSurvivesPreviewAndRestoringDefaults(ViiperVirtualDeviceType type)
    {
        WithOutput(type, (output, device) =>
        {
            byte[] hit = type switch
            {
                ViiperVirtualDeviceType.Xbox360 or ViiperVirtualDeviceType.DualShock3 => [16, 8],
                ViiperVirtualDeviceType.DualShock4 => [8, 16, 0, 0, 0, 0, 0],
                ViiperVirtualDeviceType.GameCube => new byte[34],
                _ => [8, 16, 0, 0, 0, 0]
            };
            if (type == ViiperVirtualDeviceType.GameCube)
            {
                hit[0] = 16;
                hit[32] = 4;
            }
            var stop = (byte[])hit.Clone();
            stop[0] = stop[1] = 0;
            device.SetRumblePreview(false, 0, true, 48);
            device.ClearRumblePreview();
            foreach (var settings in new[] { RumbleResponseSettings.Off,
                new RumbleResponseSettings(40, 250, 40), new RumbleResponseSettings(0, 0, 0) })
            {
                Global.RumbleResponse[0] = settings;
                int before = device.RumbleCalls;
                ApplyFeedback(output, hit);
                Assert.AreEqual(before + 1, device.RumbleCalls, "An earlier release must not insert an extra stop");
                Assert.AreEqual(settings.Shape(16), device.LastLeftHeavySlow);
                Assert.AreEqual(type == ViiperVirtualDeviceType.GameCube ? (byte)0 : settings.Shape(8),
                    device.LastRightLightFast);
                ApplyFeedback(output, stop);
                Assert.AreEqual(settings.Enabled, device.LastLeftHeavySlow != 0);
            }
        });
    }

    [TestMethod]
    [DataRow("hold")]
    [DataRow("fade")]
    [DataRow("defaults")]
    [DataRow("lift-only")]
    [DataRow("stale")]
    [DataRow("slot")]
    [DataRow("stream")]
    [DataRow("profile")]
    [DataRow("rebind")]
    [DataRow("disabled")]
    [DataRow("cleared")]
    public void FramedDs4RetainsOnlyFreshRequestedMotorEdges(string scenario)
    {
        WithOutput(ViiperVirtualDeviceType.DualShock4, (output, device) =>
        {
            var settings = scenario switch
            {
                "defaults" => new RumbleResponseSettings(0, 0, 0),
                "fade" => new RumbleResponseSettings(0, 0, 250),
                "lift-only" => new RumbleResponseSettings(40, 0, 0),
                _ => new RumbleResponseSettings(0, 250, 0)
            };
            Global.RumbleResponse[0] = settings;
            var buffer = new ViiperFeedbackDispatchBuffer(1, 16, 7);
            Assert.IsNull(output.CapturePendingDs4Rumble([8], 7, 0).Device);
            void Queue(byte[] value, long stream = 1, int slot = 0) =>
                Assert.IsTrue(buffer.QueueControl(value, value.Length, stream, slot,
                    output.CapturePendingDs4Rumble(value, value.Length, 0)));
            Queue([0, 16, 0, 0, 0, 0, 0]);
            Queue([8, 0, 0, 0, 0, 0, 0]);
            if (scenario == "cleared") buffer.ClearPending();
            if (scenario == "disabled") Global.EnableOutputDataToDS4[0] = false;
            byte[] final = [0, 0, 12, 34, 56, 0, 0];
            Queue(final, scenario == "stream" ? 2 : 1, scenario == "slot" ? 1 : 0);
            var latest = new byte[7];
            Assert.IsTrue(buffer.TryTakeControl(latest, out int length, out _, out _, out var pending));
            CollectionAssert.AreEqual(final, latest);
            Assert.IsFalse(buffer.TryTakeControl(latest, out _, out _, out _));
            if (scenario == "profile") Global.RumbleResponse[0] = settings with { };
            if (scenario == "rebind") SetField(typeof(ViiperOutDevice), output, "physicalControllerBindingRevision", 1L);
            // Use a controlled receipt time instead of relying on test runner scheduling.
            long at = Environment.TickCount64 - (scenario == "stale" ? 500 : 0);
            pending = pending with { HeavyAt = at, LightAt = at };
            output.ApplyFeedbackCore(latest, length, 0, true, null, 1, pending);
            bool retain = scenario is "hold" or "fade";
            Assert.AreEqual(retain, device.LastLeftHeavySlow != 0);
            Assert.AreEqual(retain, device.LastRightLightFast != 0);
            Assert.AreEqual(scenario == "disabled" ? 0 : 1, device.RumbleCalls);
        });
    }

    private const BindingFlags PrivateInstance = BindingFlags.Instance | BindingFlags.NonPublic;
    private static void SetField(Type type, object instance, string name, object value) =>
        type.GetField(name, PrivateInstance)!.SetValue(instance, value);
}
