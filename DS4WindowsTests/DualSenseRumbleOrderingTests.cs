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

            var output = new ViiperOutDevice(OutContType.None, ViiperVirtualDeviceType.DualSense);
            output.BindPhysicalController(0);
            action(output, device);
        }
        finally
        {
            Program.rootHub = previousHub;
            Global.InverseRumbleMotors[0] = previousInverse;
            Global.EnableOutputDataToDS4[0] = previousOutputEnabled;
            Global.RumbleBoost[0] = previousRumbleBoost;
        }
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

    private const BindingFlags PrivateInstance = BindingFlags.Instance | BindingFlags.NonPublic;
    private static void SetField(Type type, object instance, string name, object value) =>
        type.GetField(name, PrivateInstance)!.SetValue(instance, value);
}
