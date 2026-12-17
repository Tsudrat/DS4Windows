using DS4Windows.Haptics;

namespace DS4WindowsTests;

[TestClass]
public class DualSenseRumbleCompositorTests
{
    [TestMethod]
    public void ExpiredPcmLeaseReturnsToTheCompatibilityFloor()
    {
        var recorder = new PublicationRecorder();
        var clock = new ManualClock();
        object target = new();
        DualSenseRumbleCompositor compositor = Create(recorder, clock);

        RumbleComposition initial = compositor.Apply(target, 0, 1, 1,
            compatibilityLightFast: 33, compatibilityHeavySlow: 22,
            BuildToneFrame(750.0));

        Assert.IsTrue(initial.PcmLeaseActive,
            "The single-frame tone did not activate the PCM lease.");
        Assert.IsTrue(recorder.LastLightFast > 33,
            "The test setup did not compose PCM above the compatibility floor.");
        clock.NowMilliseconds += DualSenseRumbleCompositor.PcmLeaseExpiryMilliseconds + 1;

        Assert.IsTrue(compositor.RetireExpiredPcmLease(),
            "The active PCM lease did not expire at its deadline.");
        Assert.AreEqual((byte)33, recorder.LastLightFast,
            "Expiry dropped the compatibility light-motor level.");
        Assert.AreEqual((byte)22, recorder.LastHeavySlow,
            "Expiry dropped the compatibility heavy-motor level.");
    }

    [TestMethod]
    public void PcmInputConversionModeReachesTheConverter()
    {
        object target = new();
        byte[] residue = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        for (int index = 0; index < residue.Length; index++)
        {
            residue[index] = 0xff;
        }

        var legacyRecorder = new PublicationRecorder();
        DualSenseRumbleCompositor legacy = Create(legacyRecorder, new ManualClock());
        RumbleComposition legacyComposition = legacy.Apply(target, 0, 1, 1,
            0, 0, residue, legacyBox16Quantization: true);

        var symmetricRecorder = new PublicationRecorder();
        DualSenseRumbleCompositor symmetric = Create(symmetricRecorder, new ManualClock());
        RumbleComposition symmetricComposition = symmetric.Apply(target, 0, 1, 1,
            0, 0, residue, legacyBox16Quantization: false);

        Assert.AreEqual((byte)0, legacyComposition.HeavySlow);
        Assert.AreEqual((byte)0, legacyComposition.LightFast);
        Assert.IsTrue(symmetricComposition.HeavySlow > 0 || symmetricComposition.LightFast > 0,
            "The converter did not receive the symmetric-truncation input mode.");
    }

    [TestMethod]
    public void RepeatedPcmEffectRepublishesAfterLeaseExpiry()
    {
        var recorder = new PublicationRecorder();
        var clock = new ManualClock();
        object target = new();
        DualSenseRumbleCompositor compositor = Create(recorder, clock);
        byte[] effect = BuildToneFrame(750.0);

        compositor.Apply(target, 0, 1, 1, 0, 0, effect);
        Assert.IsTrue(recorder.LastLightFast > 0,
            "The first effect did not start the light motor.");
        clock.NowMilliseconds += DualSenseRumbleCompositor.PcmLeaseExpiryMilliseconds + 1;
        Assert.IsTrue(compositor.RetireExpiredPcmLease());
        Assert.AreEqual((byte)0, recorder.LastLightFast,
            "Expiry did not retire the first effect.");
        int writesAfterExpiry = recorder.WriteCount;

        compositor.Apply(target, 0, 1, 1, 0, 0, effect);

        Assert.IsTrue(recorder.WriteCount > writesAfterExpiry,
            "The repeated effect was suppressed by the publication cache.");
        Assert.IsTrue(recorder.LastLightFast > 0,
            "The repeated effect did not restart the light motor.");
    }


    [TestMethod]
    public void CompatibilityRumbleInformsPcmMotorCompensation()
    {
        byte[] silence = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        byte[] weakTone = BuildToneFrame(750.0, amplitude: 5.0);

        var afterCompatibilityRecorder = new PublicationRecorder();
        var afterCompatibilityClock = new ManualClock();
        object target = new();
        DualSenseRumbleCompositor afterCompatibility = Create(
            afterCompatibilityRecorder, afterCompatibilityClock);
        for (int frameIndex = 0; frameIndex < 6; frameIndex++)
        {
            afterCompatibility.Apply(target, 0, 1, 1,
                compatibilityLightFast: 220, compatibilityHeavySlow: 0, silence);
            afterCompatibilityClock.NowMilliseconds += 10;
        }
        afterCompatibility.Apply(target, 0, 1, 1, 0, 0, weakTone);

        var cleanRecorder = new PublicationRecorder();
        var cleanClock = new ManualClock();
        DualSenseRumbleCompositor clean = Create(cleanRecorder, cleanClock);
        for (int frameIndex = 0; frameIndex < 6; frameIndex++)
        {
            clean.Apply(target, 0, 1, 1, 0, 0, silence);
            cleanClock.NowMilliseconds += 10;
        }
        clean.Apply(target, 0, 1, 1, 0, 0, weakTone);

        Assert.IsTrue(afterCompatibilityRecorder.LastLightFast < cleanRecorder.LastLightFast,
            $"Strong compatibility rumble should leave the motor model coasting, got after-compat={afterCompatibilityRecorder.LastLightFast}, clean={cleanRecorder.LastLightFast}.");
    }

    [TestMethod]
    public void ScalarOnlyGenerationChangeRetiresThePreviousPcmLease()
    {
        var recorder = new PublicationRecorder();
        var clock = new ManualClock();
        object target = new();
        DualSenseRumbleCompositor compositor = Create(recorder, clock);

        compositor.Apply(target, 0, 1, 1, 0, 0, BuildToneFrame(750.0));
        Assert.IsTrue(recorder.LastLightFast > 0,
            "The PCM setup frame did not start rumble.");

        RumbleComposition transition = compositor.Apply(target, 0, 2, 1,
            0, 0, default);

        Assert.IsFalse(transition.PcmLeaseActive,
            "The prior PCM lease survived a stream-generation change.");
        Assert.AreEqual((byte)0, recorder.LastLightFast,
            "The generation change did not retire converted PCM output.");
    }

    [TestMethod]
    public void ExplicitTargetChangeStopsThePreviousTarget()
    {
        var recorder = new PublicationRecorder();
        var clock = new ManualClock();
        object firstTarget = new();
        object secondTarget = new();
        DualSenseRumbleCompositor compositor = Create(recorder, clock);

        compositor.Apply(firstTarget, 0, 1, 1, 33, 22, BuildToneFrame(750.0));
        Assert.IsTrue(recorder.LastLightFast > 33,
            "The setup did not compose PCM above the compatibility floor.");
        int writesBeforeRebind = recorder.WriteCount;

        compositor.Retarget(secondTarget, 1, 2);

        Assert.AreEqual(writesBeforeRebind + 1, recorder.WriteCount,
            "The target-change notification did not release the previous target.");
        Assert.AreSame(firstTarget, recorder.LastTarget,
            "The release write was not directed at the previous target.");
        Assert.AreEqual((byte)0, recorder.LastLightFast);
        Assert.AreEqual((byte)0, recorder.LastHeavySlow);
    }

    [TestMethod]
    public void SameTargetGenerationChangePublishesTheCurrentFloorOnce()
    {
        var recorder = new PublicationRecorder();
        var clock = new ManualClock();
        object target = new();
        DualSenseRumbleCompositor compositor = Create(recorder, clock);

        compositor.Apply(target, 0, 1, 1, 11, 10, BuildToneFrame(750.0));
        int writesBeforeTransition = recorder.WriteCount;

        RumbleComposition transition = compositor.Apply(target, 0, 2, 1,
            77, 66, default);

        Assert.AreEqual(writesBeforeTransition + 1, recorder.WriteCount,
            "The generation transition replayed the previous compatibility floor before publishing the current one.");
        Assert.AreEqual((byte)77, recorder.LastLightFast);
        Assert.AreEqual((byte)66, recorder.LastHeavySlow);
        Assert.AreEqual((byte)77, transition.LightFast);
        Assert.AreEqual((byte)66, transition.HeavySlow);
    }

    [TestMethod]
    public void StaleGenerationCannotReclaimTargetOrRumbleState()
    {
        var recorder = new PublicationRecorder();
        var clock = new ManualClock();
        object target = new();
        DualSenseRumbleCompositor compositor = Create(recorder, clock);

        compositor.Apply(target, 0, 2, 1, 55, 44, default);
        int writesBeforeStaleFrame = recorder.WriteCount;
        RumbleComposition stale = compositor.Apply(target, 0, 1, 1,
            99, 88, BuildToneFrame(750.0));

        Assert.AreEqual((byte)55, stale.LightFast,
            "A stale generation overwrote the retained compatibility level.");
        Assert.AreEqual((byte)44, stale.HeavySlow,
            "A stale generation overwrote the retained compatibility level.");
        Assert.IsFalse(stale.PcmLeaseActive,
            "A stale generation reactivated PCM state.");
        Assert.AreEqual(writesBeforeStaleFrame, recorder.WriteCount,
            "A stale generation published motor state.");
        Assert.AreEqual((byte)55, recorder.LastLightFast);
        Assert.AreEqual((byte)44, recorder.LastHeavySlow);
    }

    [TestMethod]
    public void StaleBindingRevisionCannotReclaimTargetOrReleaseReplacement()
    {
        var recorder = new PublicationRecorder();
        var clock = new ManualClock();
        object firstTarget = new();
        object replacementTarget = new();
        DualSenseRumbleCompositor compositor = Create(recorder, clock);

        compositor.Apply(firstTarget, 0, 1, 1, 0, 0, default);
        compositor.Retarget(replacementTarget, 1, 2);
        compositor.Apply(replacementTarget, 1, 1, 2, 80, 70, default);
        Assert.AreEqual((byte)80, recorder.LastLightFast,
            "The replacement target did not start rumble.");
        int writesBeforeLateFrame = recorder.WriteCount;

        RumbleComposition late = compositor.Apply(firstTarget, 0, 1, 1,
            99, 88, default);

        Assert.AreEqual((byte)80, late.LightFast,
            "A stale binding revision overwrote the replacement compatibility level.");
        Assert.AreEqual((byte)70, late.HeavySlow,
            "A stale binding revision overwrote the replacement compatibility level.");
        Assert.AreEqual(writesBeforeLateFrame, recorder.WriteCount,
            "A stale binding revision released or republished the replacement target.");
        Assert.AreSame(replacementTarget, recorder.LastTarget);
        Assert.AreEqual((byte)80, recorder.LastLightFast);
        Assert.AreEqual((byte)70, recorder.LastHeavySlow);
    }

    [TestMethod]
    public void StaleBindingRevisionCannotReclaimTargetAfterUnbind()
    {
        var recorder = new PublicationRecorder();
        var clock = new ManualClock();
        object firstTarget = new();
        DualSenseRumbleCompositor compositor = Create(recorder, clock);

        compositor.Apply(firstTarget, 0, 1, 1, 33, 22, default);
        compositor.Retarget(null, -1, 2);
        int writesBeforeLateFrame = recorder.WriteCount;

        RumbleComposition late = compositor.Apply(firstTarget, 0, 1, 1,
            33, 22, default);

        Assert.AreEqual(writesBeforeLateFrame, recorder.WriteCount,
            "A stale binding revision reclaimed the old target after unbind.");
        Assert.AreEqual((byte)33, late.LightFast,
            "A stale binding revision overwrote the retained compatibility level.");
        Assert.AreEqual((byte)22, late.HeavySlow,
            "A stale binding revision overwrote the retained compatibility level.");
    }

    [TestMethod]
    public void TargetChangeStopsPreviousTargetAndRepublishesEvenWhenMotorLevelsMatch()
    {
        var recorder = new PublicationRecorder();
        var clock = new ManualClock();
        object firstTarget = new();
        object secondTarget = new();
        DualSenseRumbleCompositor compositor = Create(recorder, clock);

        compositor.Apply(firstTarget, 0, 1, 1, 33, 22, default);
        compositor.Apply(secondTarget, 1, 1, 2, 33, 22, default);

        Assert.AreEqual(3, recorder.WriteCount,
            "The target change did not release the old target and invalidate target-specific publication state.");
        Assert.AreSame(secondTarget, recorder.LastTarget);
        Assert.AreEqual(1, recorder.LastTargetIndex);
    }

    [TestMethod]
    public void ExplicitInvalidationIsRequiredAfterUntrackedExternalMotorStop()
    {
        var recorder = new PublicationRecorder();
        var clock = new ManualClock();
        object target = new();
        DualSenseRumbleCompositor compositor = Create(recorder, clock);

        compositor.Apply(target, 0, 1, 1, 33, 22, default);
        recorder.ExternalStop();
        compositor.Apply(target, 0, 1, 1, 33, 22, default);
        Assert.AreEqual(1, recorder.WriteCount,
            "An unobserved external motor stop should not repeatedly restart unchanged retained rumble.");

        compositor.InvalidatePublication();
        compositor.Apply(target, 0, 1, 1, 33, 22, default);

        Assert.AreEqual(2, recorder.WriteCount,
            "Explicit invalidation did not republish the retained motor level.");
        Assert.AreEqual((byte)33, recorder.LastLightFast);
        Assert.AreEqual((byte)22, recorder.LastHeavySlow);
    }

    [TestMethod]
    public void RejectedPublicationIsRetriedWhenTheNextCompositionArrives()
    {
        var recorder = new PublicationRecorder { AcceptPublications = false };
        var clock = new ManualClock();
        object target = new();
        DualSenseRumbleCompositor compositor = Create(recorder, clock);

        RumbleComposition rejected = compositor.Apply(target, 0, 1, 1,
            33, 22, default);
        Assert.IsFalse(rejected.Published,
            "A rejected publication was incorrectly reported as written.");
        Assert.AreEqual(0, recorder.WriteCount);

        recorder.AcceptPublications = true;
        RumbleComposition retry = compositor.Apply(target, 0, 1, 1,
            33, 22, default);

        Assert.IsTrue(retry.Published,
            "A previously rejected publication was treated as cached state.");
        Assert.AreEqual(1, recorder.WriteCount);
        Assert.AreEqual((byte)33, recorder.LastLightFast);
    }

    [TestMethod]
    public void SilentPcmStillUsesTheBoundedMediaLease()
    {
        var recorder = new PublicationRecorder();
        var clock = new ManualClock();
        object target = new();
        DualSenseRumbleCompositor compositor = Create(recorder, clock);

        RumbleComposition silent = compositor.Apply(target, 0, 1, 1, 0, 0,
            new byte[DualSensePcmRumbleConverter.InterleavedFrameLength]);

        Assert.IsTrue(silent.PcmLeaseActive,
            "Silent media did not arm the bounded PCM lease.");
        clock.NowMilliseconds += DualSenseRumbleCompositor.PcmLeaseExpiryMilliseconds + 1;
        Assert.IsTrue(compositor.RetireExpiredPcmLease(),
            "A silent media lease did not expire at its deadline.");
    }

    [TestMethod]
    public void ExpiryWaitIsCappedToTheRemainingLeaseDeadline()
    {
        var recorder = new PublicationRecorder();
        var clock = new ManualClock();
        object target = new();
        DualSenseRumbleCompositor compositor = Create(recorder, clock);

        compositor.Apply(target, 0, 1, 1, 0, 0, BuildToneFrame(750.0));

        Assert.AreEqual(DualSenseRumbleCompositor.PcmLeaseExpiryMilliseconds,
            compositor.GetPcmLeaseExpiryWaitMilliseconds(100),
            "A fresh PCM lease did not cap the empty-queue wait to its full deadline.");
        clock.NowMilliseconds += 20;
        Assert.AreEqual(DualSenseRumbleCompositor.PcmLeaseExpiryMilliseconds - 20,
            compositor.GetPcmLeaseExpiryWaitMilliseconds(100),
            "The empty-queue wait did not track the remaining PCM deadline.");
    }

    private static DualSenseRumbleCompositor Create(
        PublicationRecorder recorder, ManualClock clock) =>
        new(recorder.Publish, null, clock.GetTimestamp,
            clock.GetElapsedMilliseconds);

    private static byte[] BuildToneFrame(double frequencyHz, double amplitude = 80.0)
    {
        byte[] frame = new byte[DualSensePcmRumbleConverter.InterleavedFrameLength];
        double phaseStep = 2.0 * Math.PI * frequencyHz /
            DualSensePcmRumbleConverter.SampleRate;
        double phase = 0.0;
        for (int sample = 0; sample <
            DualSensePcmRumbleConverter.SamplesPerChannelPerFrame; sample++)
        {
            byte value = unchecked((byte)(sbyte)Math.Round(Math.Sin(phase) * amplitude));
            frame[sample * 2] = value;
            frame[sample * 2 + 1] = value;
            phase += phaseStep;
        }
        return frame;
    }

    private sealed class ManualClock
    {
        internal long NowMilliseconds = 1;

        internal long GetTimestamp() => NowMilliseconds;

        internal double GetElapsedMilliseconds(long startingTimestamp) =>
            NowMilliseconds - startingTimestamp;
    }

    private sealed class PublicationRecorder
    {
        internal bool AcceptPublications { get; set; } = true;
        internal int WriteCount { get; private set; }
        internal object LastTarget { get; private set; }
        internal int LastTargetIndex { get; private set; } = -1;
        internal byte LastLightFast { get; private set; }
        internal byte LastHeavySlow { get; private set; }

        internal bool Publish(object target, int targetIndex,
            byte lightFast, byte heavySlow, bool leaseRetirement)
        {
            if (!AcceptPublications)
            {
                return false;
            }

            WriteCount++;
            LastTarget = target;
            LastTargetIndex = targetIndex;
            LastLightFast = lightFast;
            LastHeavySlow = heavySlow;
            return true;
        }

        internal void ExternalStop()
        {
            LastLightFast = 0;
            LastHeavySlow = 0;
        }
    }
}
