using DS4Windows.Haptics;

namespace DS4WindowsTests;

[TestClass]
public class DualSensePcmRumbleConverterTests
{
    [TestMethod]
    public void LowFrequencyEnergyFavorsTheHeavyMotor()
    {
        var converter = new DualSensePcmRumbleConverter();
        PcmRumbleOutput output = RunTone(converter, 60.0, 18);

        Assert.IsTrue(output.HeavySlow > output.LightFast,
            $"60 Hz energy routed heavy={output.HeavySlow}, light={output.LightFast}.");
        Assert.AreEqual((byte)227, output.HeavySlow);
        Assert.AreEqual((byte)0, output.LightFast);
    }

    [TestMethod]
    public void HighFrequencyEnergyFavorsTheLightMotor()
    {
        var converter = new DualSensePcmRumbleConverter();
        PcmRumbleOutput output = RunTone(converter, 750.0, 18);

        Assert.IsTrue(output.LightFast > output.HeavySlow,
            $"750 Hz energy routed heavy={output.HeavySlow}, light={output.LightFast}.");
        Assert.AreEqual((byte)0, output.HeavySlow);
        Assert.AreEqual((byte)255, output.LightFast);
    }

    [TestMethod]
    public void ShortImpulseProducesMotorOutput()
    {
        var converter = new DualSensePcmRumbleConverter();
        byte[] frame = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        for (int sample = 0; sample < 10; sample++)
        {
            frame[sample * 2] = unchecked((byte)(sbyte)(sample % 2 == 0 ? 90 : -90));
            frame[sample * 2 + 1] = frame[sample * 2];
        }

        PcmRumbleOutput output = converter.ProcessInterleavedFrame(frame);

        Assert.IsTrue(output.HeavySlow > 0 || output.LightFast > 0,
            "A short transient must not disappear below the motor startup threshold.");
    }

    [TestMethod]
    public void SilenceHardGateStopsResidualOutput()
    {
        var converter = new DualSensePcmRumbleConverter();
        PcmRumbleOutput output = RunTone(converter, 120.0, 8);
        Assert.IsTrue(output.HeavySlow > 0 || output.LightFast > 0);

        byte[] silence = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        converter.ProcessInterleavedFrame(silence);
        output = converter.ProcessInterleavedFrame(silence);

        Assert.AreEqual((byte)0, output.HeavySlow);
        Assert.AreEqual((byte)0, output.LightFast);
    }

    [TestMethod]
    public void LegacyNegativeOneLsbResidueBehavesLikeSilence()
    {
        var residue = new DualSensePcmRumbleConverter();
        var silence = new DualSensePcmRumbleConverter();
        byte[] residueFrame = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        byte[] silentFrame = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        for (int index = 0; index < residueFrame.Length; index++)
        {
            residueFrame[index] = 0xff;
        }

        for (int frameIndex = 0; frameIndex < 6; frameIndex++)
        {
            PcmRumbleOutput actual = residue.ProcessInterleavedFrame(residueFrame);
            PcmRumbleOutput expected = silence.ProcessInterleavedFrame(silentFrame);
            Assert.AreEqual(expected.HeavySlow, actual.HeavySlow);
            Assert.AreEqual(expected.LightFast, actual.LightFast);
        }
    }

    [TestMethod]
    public void NegativeOneLsbRemainsSignalForSymmetricallyTruncatedInput()
    {
        var converter = new DualSensePcmRumbleConverter();
        byte[] frame = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        for (int index = 0; index < frame.Length; index++)
        {
            frame[index] = 0xff;
        }

        PcmRumbleOutput output = converter.ProcessInterleavedFrame(frame,
            legacyBox16Quantization: false);

        Assert.IsTrue(output.HeavySlow > 0 || output.LightFast > 0,
            "A symmetrically truncated -1 LSB sample is a real weak input, not legacy quantization residue.");
    }

    [TestMethod]
    public void WeakBipolarOneLsbFramesKeepTheirNegativeHalfWaves()
    {
        var legacy = new DualSensePcmRumbleConverter();
        var symmetric = new DualSensePcmRumbleConverter();
        byte[] frame = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        for (int sample = 0; sample < DualSensePcmRumbleConverter.SamplesPerChannelPerFrame; sample++)
        {
            byte value = unchecked((byte)(sbyte)(sample % 2 == 0 ? 1 : -1));
            frame[sample * 2] = value;
            frame[sample * 2 + 1] = value;
        }

        PcmRumbleOutput actual = legacy.ProcessInterleavedFrame(frame,
            legacyBox16Quantization: true);
        PcmRumbleOutput expected = symmetric.ProcessInterleavedFrame(frame,
            legacyBox16Quantization: false);

        Assert.AreEqual(expected.HeavySlow, actual.HeavySlow);
        Assert.AreEqual(expected.LightFast, actual.LightFast);
    }

    [TestMethod]
    public void StrongBipolarFramesKeepNegativeOneLsbSamples()
    {
        var legacy = new DualSensePcmRumbleConverter();
        var symmetric = new DualSensePcmRumbleConverter();
        byte[] frame = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        sbyte[] cycle = { 2, 8, 2, -1, -1, -8, -2, -1 };
        for (int sample = 0; sample < DualSensePcmRumbleConverter.SamplesPerChannelPerFrame; sample++)
        {
            byte value = unchecked((byte)cycle[sample % cycle.Length]);
            frame[sample * 2] = value;
            frame[sample * 2 + 1] = value;
        }

        for (int frameIndex = 0; frameIndex < 4; frameIndex++)
        {
            PcmRumbleOutput actual = legacy.ProcessInterleavedFrame(frame,
                legacyBox16Quantization: true);
            PcmRumbleOutput expected = symmetric.ProcessInterleavedFrame(frame,
                legacyBox16Quantization: false);
            Assert.AreEqual(expected.HeavySlow, actual.HeavySlow,
                $"Strong-frame -1 LSB samples must not be treated as weak-tail residue at frame {frameIndex}.");
            Assert.AreEqual(expected.LightFast, actual.LightFast,
                $"Strong-frame -1 LSB samples must not be treated as weak-tail residue at frame {frameIndex}.");
        }
    }

    [TestMethod]
    public void FullScaleNegativeInputDoesNotOverflowTheFrameScan()
    {
        var converter = new DualSensePcmRumbleConverter();
        byte[] frame = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        for (int index = 0; index < frame.Length; index++)
        {
            frame[index] = 0x80;
        }

        converter.ProcessInterleavedFrame(frame);
    }

    [TestMethod]
    public void HardSilenceClearsLoudEnergyBeforeAQuietEffect()
    {
        var afterLoudBurst = new DualSensePcmRumbleConverter();
        RunTone(afterLoudBurst, 750.0, 8, amplitude: 80.0);
        byte[] silence = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        RunSilence(afterLoudBurst, 20);

        var cleanSilence = new DualSensePcmRumbleConverter();
        RunSilence(cleanSilence, 20);

        for (int frameIndex = 0; frameIndex < 3; frameIndex++)
        {
            PcmRumbleOutput expected = RunTone(cleanSilence, 750.0, 1, amplitude: 2.0);
            PcmRumbleOutput actual = RunTone(afterLoudBurst, 750.0, 1, amplitude: 2.0);
            Assert.AreEqual(expected.HeavySlow, actual.HeavySlow,
                $"Heavy motor leaked loud-frame energy at weak frame {frameIndex}.");
            Assert.AreEqual(expected.LightFast, actual.LightFast,
                $"Light motor leaked loud-frame energy at weak frame {frameIndex}.");
        }
    }


    [TestMethod]
    public void HardSilencePreservesTheCoastingMotorEstimate()
    {
        byte[] silence = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        var afterLoudBurst = new DualSensePcmRumbleConverter();
        RunTone(afterLoudBurst, 750.0, 18, amplitude: 80.0);
        afterLoudBurst.ProcessInterleavedFrame(silence);
        afterLoudBurst.ProcessInterleavedFrame(silence);

        var cleanSilence = new DualSensePcmRumbleConverter();
        cleanSilence.ProcessInterleavedFrame(silence);
        cleanSilence.ProcessInterleavedFrame(silence);

        PcmRumbleOutput afterCoasting = RunTone(afterLoudBurst, 750.0, 1, amplitude: 5.0);
        PcmRumbleOutput afterCleanSilence = RunTone(cleanSilence, 750.0, 1, amplitude: 5.0);

        Assert.IsTrue(afterCoasting.LightFast < afterCleanSilence.LightFast,
            $"A coasting motor should reduce the weak follow-on drive, got coasting={afterCoasting.LightFast}, clean={afterCleanSilence.LightFast}.");
    }

    [TestMethod]
    public void StereoAttackBiasesTheMatchingGripAndTheBodyFollows()
    {
        var highLeft = new DualSensePcmRumbleConverter();
        PcmRumbleOutput[] highSequence = RunToneSequence(highLeft, 240.0, 18,
            leftScale: 1.0, rightScale: 0.0);
        Assert.IsTrue(highSequence[0].HeavySlow > 0,
            "A left-sided high-frequency attack should include the left heavy grip at onset.");
        Assert.IsTrue(highSequence[^1].HeavySlow > highSequence[^1].LightFast,
            "A fully left-lateralized sustained body should reallocate toward the left heavy grip.");

        var lowRight = new DualSensePcmRumbleConverter();
        PcmRumbleOutput[] lowSequence = RunToneSequence(lowRight, 60.0, 18,
            leftScale: 0.0, rightScale: 1.0);
        Assert.IsTrue(lowSequence[0].LightFast > 0,
            "A right-sided low-frequency attack should include the right light grip at onset.");
        Assert.IsTrue(lowSequence[^1].LightFast > lowSequence[^1].HeavySlow,
            "A fully right-lateralized sustained body should reallocate toward the right light grip.");
    }

    [TestMethod]
    public void CenteredSustainedContentStaysFrequencyPure()
    {
        var high = new DualSensePcmRumbleConverter();
        PcmRumbleOutput highOutput = RunTone(high, 240.0, 18,
            leftScale: 1.0, rightScale: 1.0);
        Assert.AreEqual((byte)0, highOutput.HeavySlow,
            "A centered high-frequency body must not be pulled onto the heavy motor.");
        Assert.IsTrue(highOutput.LightFast > 0);

        var low = new DualSensePcmRumbleConverter();
        PcmRumbleOutput lowOutput = RunTone(low, 60.0, 18,
            leftScale: 1.0, rightScale: 1.0);
        Assert.AreEqual((byte)227, lowOutput.HeavySlow,
            "A centered low-frequency body should be byte-identical to frequency-pure routing.");
        Assert.AreEqual((byte)0, lowOutput.LightFast);
    }

    [TestMethod]
    public void DirectionalReallocationReleasesAfterSustainedCenteredContent()
    {
        var converter = new DualSensePcmRumbleConverter();
        RunTone(converter, 240.0, 18, leftScale: 1.0, rightScale: 0.0);

        PcmRumbleOutput centered = RunTone(converter, 240.0, 24,
            leftScale: 1.0, rightScale: 1.0);

        Assert.AreEqual((byte)0, centered.HeavySlow,
            "Once lateralized content ends, centered high-frequency input should return to the light motor.");
        Assert.IsTrue(centered.LightFast > 0);
    }

    [TestMethod]
    public void CenteredAttackAfterLateralizedSilenceDoesNotInheritStaleDirection()
    {
        var converter = new DualSensePcmRumbleConverter();
        RunTone(converter, 240.0, 18, leftScale: 1.0, rightScale: 0.0);
        for (int frameIndex = 0; frameIndex < 2; frameIndex++)
        {
            converter.ProcessInterleavedFrame(
                new byte[DualSensePcmRumbleConverter.InterleavedFrameLength]);
        }

        PcmRumbleOutput[] attack = RunToneSequence(converter, 750.0, 4, amplitude: 80.0);

        for (int frameIndex = 0; frameIndex < attack.Length; frameIndex++)
        {
            Assert.AreEqual((byte)0, attack[frameIndex].HeavySlow,
                $"Frame {frameIndex}: a centered high-frequency attack after silence must not " +
                "inherit the expired lateralized grip; the lease bridges dips in ongoing " +
                "lateralized content, not new centered events.");
        }
    }

    [TestMethod]
    public void PanningTowardTheLightGripDoesNotWeakenIt()
    {
        var converter = new DualSensePcmRumbleConverter();
        PcmRumbleOutput output = RunTone(converter, 240.0, 30,
            leftScale: 0.5, rightScale: 1.0);

        Assert.AreEqual((byte)0, output.HeavySlow,
            "High-frequency content panned toward the light grip already favors that grip " +
            "under frequency routing; reallocation must not transfer energy away from it.");
        Assert.IsTrue(output.LightFast > 0);
    }

    [TestMethod]
    public void WeakQuantizationEdgeDoesNotOpenDirectionalReallocation()
    {
        var converter = new DualSensePcmRumbleConverter();
        // A one- or two-LSB single-channel leading edge is quantization noise,
        // not directional evidence, even though it reads as fully lateralized.
        for (int frameIndex = 0; frameIndex < 4; frameIndex++)
        {
            byte[] edge = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
            for (int sample = 0; sample < DualSensePcmRumbleConverter.SamplesPerChannelPerFrame; sample++)
            {
                edge[sample * 2 + 1] = unchecked((byte)(sbyte)(sample % 2 == 0 ? 1 : -1));
            }
            converter.ProcessInterleavedFrame(edge);
        }

        PcmRumbleOutput output = RunTone(converter, 240.0, 18,
            amplitude: 80.0, leftScale: 1.0, rightScale: 1.0);

        Assert.AreEqual((byte)0, output.HeavySlow,
            "Quantization-edge noise must not pull later centered content onto the heavy motor.");
        Assert.IsTrue(output.LightFast > 0);
    }

    [TestMethod]
    public void FrequencyOwnershipReleasesWhenTheOppositeBandIsPersistent()
    {
        var converter = new DualSensePcmRumbleConverter();
        RunTone(converter, 60.0, 18);

        PcmRumbleOutput[] transition = RunToneSequence(converter, 240.0, 12);

        Assert.IsTrue(transition[0].HeavySlow > 0,
            "Low-frequency ownership should not disappear on the first high-frequency frame.");
        Assert.AreEqual((byte)104, transition[0].HeavySlow);
        Assert.AreEqual((byte)190, transition[0].LightFast);
        Assert.AreEqual((byte)0, transition[3].HeavySlow);
        Assert.AreEqual((byte)255, transition[3].LightFast);
        Assert.AreEqual((byte)0, transition[^1].HeavySlow,
            "Persistent high-frequency energy should release low-frequency ownership.");
        Assert.IsTrue(transition[^1].LightFast > 0);
    }

    [TestMethod]
    public void QuietOppositeBandEffectDoesNotInheritOwnerClamp()
    {
        var converter = new DualSensePcmRumbleConverter();
        RunTone(converter, 60.0, 18, amplitude: 80.0);
        RunSilence(converter, 4);

        PcmRumbleOutput output = RunTone(converter, 138.0, 18, amplitude: 2.0);

        Assert.IsTrue(output.LightFast > output.HeavySlow,
            $"A quiet high-band effect should not be forced onto the heavy motor: heavy={output.HeavySlow}, light={output.LightFast}.");

        byte[] silence = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        output = converter.ProcessInterleavedFrame(silence);
        Assert.AreEqual((byte)0, output.HeavySlow,
            $"The quiet effect's release frame must not start the idle heavy motor: heavy={output.HeavySlow}, light={output.LightFast}.");
    }

    [TestMethod]
    public void SilentFramesDoNotConfirmFrequencyOwnership()
    {
        var converter = new DualSensePcmRumbleConverter();
        RunTone(converter, 60.0, 1, amplitude: 80.0);
        RunSilence(converter, 4);

        PcmRumbleOutput output = RunTone(converter, 125.0, 18, amplitude: 50.0);

        Assert.IsTrue(output.LightFast > output.HeavySlow,
            $"Silent frames must not manufacture low-band ownership: heavy={output.HeavySlow}, light={output.LightFast}.");
    }

    [TestMethod]
    public void ProcessingAllocatesNothingAfterWarmup()
    {
        var converter = new DualSensePcmRumbleConverter();
        byte[] frame = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        for (int index = 0; index < frame.Length; index++)
        {
            frame[index] = unchecked((byte)(sbyte)((index * 29 & 0x7f) - 64));
        }
        for (int index = 0; index < 128; index++)
        {
            converter.ProcessInterleavedFrame(frame);
        }

        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int index = 0; index < 10_000; index++)
        {
            converter.ProcessInterleavedFrame(frame);
        }
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;

        Assert.AreEqual(0L, allocated);
    }

    [TestMethod]
    public void RejectsPartialFrames()
    {
        var converter = new DualSensePcmRumbleConverter();
        Assert.ThrowsExactly<ArgumentException>(() =>
            converter.ProcessInterleavedFrame(new byte[63]));
    }


    private static void RunSilence(DualSensePcmRumbleConverter converter, int frames)
    {
        byte[] silence = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        for (int frameIndex = 0; frameIndex < frames; frameIndex++)
        {
            converter.ProcessInterleavedFrame(silence);
        }
    }

    private static PcmRumbleOutput RunTone(
        DualSensePcmRumbleConverter converter, double frequencyHz, int frames,
        double amplitude = 80.0, double leftScale = 1.0, double rightScale = 1.0) =>
        RunToneSequence(converter, frequencyHz, frames, amplitude, leftScale, rightScale)[^1];

    private static PcmRumbleOutput[] RunToneSequence(
        DualSensePcmRumbleConverter converter, double frequencyHz, int frames,
        double amplitude = 80.0, double leftScale = 1.0, double rightScale = 1.0)
    {
        double phase = 0.0;
        double phaseStep = 2.0 * Math.PI * frequencyHz / DualSensePcmRumbleConverter.SampleRate;
        var outputs = new PcmRumbleOutput[frames];
        for (int frameIndex = 0; frameIndex < frames; frameIndex++)
        {
            byte[] frame = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
            for (int sample = 0; sample < DualSensePcmRumbleConverter.SamplesPerChannelPerFrame; sample++)
            {
                double value = Math.Sin(phase) * amplitude;
                frame[sample * 2] = unchecked((byte)(sbyte)Math.Round(value * leftScale));
                frame[sample * 2 + 1] = unchecked((byte)(sbyte)Math.Round(value * rightScale));
                phase += phaseStep;
            }
            outputs[frameIndex] = converter.ProcessInterleavedFrame(frame);
        }
        return outputs;
    }
}
