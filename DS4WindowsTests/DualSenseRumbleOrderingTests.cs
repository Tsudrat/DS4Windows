using System.Diagnostics;
using System.Reflection;
using System.Runtime.CompilerServices;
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
            long expiredTimestamp = Stopwatch.GetTimestamp() - Stopwatch.Frequency;
            SetField(typeof(ViiperOutDevice), output,
                "pcmRumbleLastFrameTimestamp", expiredTimestamp);
            typeof(ViiperOutDevice).GetMethod("ExpireInactivePcmRumble", PrivateInstance)!
                .Invoke(output, null);

            Assert.AreEqual((byte)33, device.LastRightLightFast,
                "Expiry dropped the compatibility light-motor command.");
            Assert.AreEqual((byte)22, device.LastLeftHeavySlow,
                "Expiry dropped the compatibility heavy-motor command.");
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
            SetField(typeof(ViiperOutDevice), output, "lastInputDeviceIndex", 0);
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

        public override void setRumble(byte rightLightFastMotor, byte leftHeavySlowMotor)
        {
            RumbleCalls++;
            LastRightLightFast = rightLightFastMotor;
            LastLeftHeavySlow = leftHeavySlowMotor;
        }
    }

    private const BindingFlags PrivateInstance = BindingFlags.Instance | BindingFlags.NonPublic;
    private static void SetField(Type type, object instance, string name, object value) =>
        type.GetField(name, PrivateInstance)!.SetValue(instance, value);
}
