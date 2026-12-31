using System;

namespace DS4Windows.Haptics
{
    /// <summary>
    /// Ordered output for a conventional two-motor ERM controller.
    /// </summary>
    public readonly struct PcmRumbleOutput
    {
        public PcmRumbleOutput(byte heavySlow, byte lightFast)
        {
            HeavySlow = heavySlow;
            LightFast = lightFast;
        }

        public byte HeavySlow { get; }
        public byte LightFast { get; }
    }

    /// <summary>
    /// Stateful, allocation-free-per-frame conversion of one 3 kHz interleaved
    /// stereo DualSense haptics frame into heavy/light ERM motor commands.
    /// This type deliberately has no VIIPER, HID, or controller dependencies so
    /// the DSP core can be replaced, moved to native code, or extracted as a
    /// standalone implementation.
    /// </summary>
    public sealed class DualSensePcmRumbleConverter
    {
        public const int SampleRate = 3000;
        public const int SamplesPerChannelPerFrame = 32;
        public const int InterleavedFrameLength = SamplesPerChannelPerFrame * 2;

        private const double CrossoverHz = 120.0;
        private const double FrameMs = SamplesPerChannelPerFrame * 1000.0 / SampleRate;
        private const double NoiseGate = 0.004;
        private const double Gain = 2.0;
        private const double Gamma = 0.75;
        private const double PulseGain = 3.0;
        private const double MaskRatio = 0.35;
        private const double FeedforwardGain = 0.35;
        private const double BrakeGain = 0.50;
        private const double HighFrequencyOutputGain = 1.15;
        private const double OwnerEnterShare = 0.55;
        private const double OwnerSwitchShare = 0.62;
        private const double OwnerClampMargin = 0.05;
        private const double OwnerClearOppositeShare = 0.80;
        private const double OwnerMinimumAmplitude = 0.015;
        private const int OwnerEnterConfirmFrames = 2;
        private const int OwnerSwitchConfirmFrames = 4;
        private const int OwnerSilenceResetFrames = 12;
        private const double DirectionalReallocationStrength = 1.0;

        // Perceptual equalization for the mismatched rotors: the light motor
        // physically produces less perceptible force per command byte, and its
        // weak and mid-range output under-reads the most. A lower gamma exponent
        // lifts exactly that range (a 0.6 exponent boosts weak output ~20% while
        // near-saturated output barely changes); equal to Gamma preserves the
        // original behavior exactly.
        private const double LightOutputGamma = Gamma;
        private const double DirectionalThreshold = 0.25;
        private const double DirectionalMinimumAmplitude = 0.02;
        private const double DirectionalSmoothingMs = 15.0;
        private const int DirectionalConfirmFrames = 2;
        private const int DirectionalNeutralLeaseFrames = 9;

        private readonly BiquadFilter[,] lowPass = new BiquadFilter[2, 2];
        private readonly BiquadFilter[,] highPass = new BiquadFilter[2, 2];
        private readonly double[] previousCommand = new double[2];
        private readonly double[] motorModelSpeed = new double[2];
        private readonly double[] pendingMotorModelCommand = new double[2];
        // A freshly constructed or reset converter represents a physically
        // stationary motor, exactly like one that has been silent for two
        // frames — initialize the off counters accordingly so the startup
        // kick applies to the first signal either way.
        private readonly int[] offFrames = new int[2] { 2, 2 };
        private readonly int[] startupFramesRemaining = new int[2];

        private readonly double attack;
        private readonly double release;
        private readonly double slowAttack;
        private readonly double fastAttack;
        private readonly double directionalAttack;

        private double accumulatedLowLeft;
        private double accumulatedLowRight;
        private double accumulatedHighLeft;
        private double accumulatedHighRight;
        private double accumulatedTotalLeft;
        private double accumulatedTotalRight;
        private double framePower;
        private int frameSamples;
        private int blockSamples;
        private int silentFrames;

        private double lowPowerEnvelope;
        private double highPowerEnvelope;
        private double totalPowerEnvelope;
        private double leftPowerEnvelope;
        private double rightPowerEnvelope;
        private double fastLowPower;
        private double slowLowPower;
        private double fastHighPower;
        private double slowHighPower;
        private double fastTotalPower;
        private double slowTotalPower;
        private bool pulseActive;
        private double pulseAgeMs;
        private double pulseLowLevel;
        private double pulseHighLevel;
        private int transientCooldown;
        // -1 high, +1 low, 0 undecided.
        private int frequencyOwner;
        private int frequencyOwnerCount;
        private int frequencyOwnerCandidate;
        private double fastDirectionalLeftPower;
        private double fastDirectionalRightPower;
        // +1 left, -1 right, 0 neutral.
        private int directionSide;
        private int directionCandidate;
        private int directionCount;
        private int directionNeutralFrames;
        private bool motorModelUpdatePending;

        public DualSensePcmRumbleConverter()
        {
            for (int channel = 0; channel < 2; channel++)
            {
                for (int section = 0; section < 2; section++)
                {
                    lowPass[channel, section] = BiquadFilter.CreateLowPass(CrossoverHz, SampleRate);
                    highPass[channel, section] = BiquadFilter.CreateHighPass(CrossoverHz, SampleRate);
                }
            }
            attack = 1.0 - Math.Exp(-FrameMs / 3.0);
            release = 1.0 - Math.Exp(-FrameMs / 12.0);
            slowAttack = 1.0 - Math.Exp(-FrameMs / 55.0);
            fastAttack = 1.0 - Math.Exp(-FrameMs / 4.0);
            directionalAttack = 1.0 - Math.Exp(-FrameMs / DirectionalSmoothingMs);
        }

        public PcmRumbleOutput ProcessInterleavedFrame(ReadOnlySpan<byte> frame,
            bool legacyBox16Quantization = true)
        {
            if (frame.Length != InterleavedFrameLength)
            {
                throw new ArgumentException(
                    "A DualSense haptics frame must contain 32 interleaved stereo samples.",
                    nameof(frame));
            }

            FinalizePendingMotorModelStep();
            bool preserveWeakBipolarLeft = false;
            bool preserveWeakBipolarRight = false;
            bool zeroWeakNegativeResidueLeft = false;
            bool zeroWeakNegativeResidueRight = false;
            if (legacyBox16Quantization)
            {
                int maxAbsLeft = 0;
                int maxAbsRight = 0;
                bool positiveLeft = false;
                bool positiveRight = false;
                bool negativeLeft = false;
                bool negativeRight = false;
                for (int sample = 0; sample < SamplesPerChannelPerFrame; sample++)
                {
                    sbyte leftRaw = unchecked((sbyte)frame[sample * 2]);
                    sbyte rightRaw = unchecked((sbyte)frame[sample * 2 + 1]);
                    maxAbsLeft = Math.Max(maxAbsLeft, Math.Abs((int)leftRaw));
                    maxAbsRight = Math.Max(maxAbsRight, Math.Abs((int)rightRaw));
                    positiveLeft |= leftRaw > 0;
                    positiveRight |= rightRaw > 0;
                    negativeLeft |= leftRaw < 0;
                    negativeRight |= rightRaw < 0;
                }
                preserveWeakBipolarLeft = maxAbsLeft <= 1 && positiveLeft && negativeLeft;
                preserveWeakBipolarRight = maxAbsRight <= 1 && positiveRight && negativeRight;
                zeroWeakNegativeResidueLeft = maxAbsLeft <= 1 && !preserveWeakBipolarLeft;
                zeroWeakNegativeResidueRight = maxAbsRight <= 1 && !preserveWeakBipolarRight;
            }

            for (int sample = 0; sample < SamplesPerChannelPerFrame; sample++)
            {
                sbyte leftRaw = unchecked((sbyte)frame[sample * 2]);
                sbyte rightRaw = unchecked((sbyte)frame[sample * 2 + 1]);
                // Legacy box16 floors every small negative mean to -1 while small
                // positive means truncate to zero. Exact -1 can therefore be quantization
                // residue rather than a trustworthy negative half-cycle of the source wave.
                // Keep it only when the same weak frame has positive evidence too;
                // there it may be part of a genuine bipolar sub-LSB oscillation.
                // Leave stronger frames unchanged: their -1 samples may be real
                // low-amplitude waveform content rather than residue.
                double left = legacyBox16Quantization && leftRaw == -1 && zeroWeakNegativeResidueLeft ?
                    0.0 : leftRaw / 128.0;
                double right = legacyBox16Quantization && rightRaw == -1 && zeroWeakNegativeResidueRight ?
                    0.0 : rightRaw / 128.0;
                ProcessSample(left, right);
            }

            return FinishFrame();
        }

        public void Reset()
        {
            ClearEnergyState();
            Array.Clear(previousCommand);
            Array.Clear(motorModelSpeed);
            // Unlike construction, a reset happens mid-stream on lease expiry:
            // the physical motor may still be coasting or driven by
            // compatibility rumble, so the startup kick must not be armed here.
            Array.Clear(offFrames);
            Array.Clear(startupFramesRemaining);
            Array.Clear(pendingMotorModelCommand);
            motorModelUpdatePending = false;
            silentFrames = 0;
            frequencyOwner = 0;
            frequencyOwnerCount = 0;
            frequencyOwnerCandidate = 0;
            directionSide = 0;
            directionCandidate = 0;
            directionCount = 0;
            directionNeutralFrames = 0;
        }

        private void ClearEnergyState()
        {
            foreach (BiquadFilter filter in lowPass) filter.Reset();
            foreach (BiquadFilter filter in highPass) filter.Reset();
            accumulatedLowLeft = accumulatedLowRight = 0.0;
            accumulatedHighLeft = accumulatedHighRight = 0.0;
            accumulatedTotalLeft = accumulatedTotalRight = 0.0;
            framePower = 0.0;
            frameSamples = 0;
            blockSamples = 0;
            lowPowerEnvelope = 0.0;
            highPowerEnvelope = 0.0;
            totalPowerEnvelope = 0.0;
            leftPowerEnvelope = 0.0;
            rightPowerEnvelope = 0.0;
            fastLowPower = slowLowPower = 0.0;
            fastHighPower = slowHighPower = 0.0;
            fastTotalPower = slowTotalPower = 0.0;
            pulseActive = false;
            pulseAgeMs = 0.0;
            pulseLowLevel = 0.0;
            pulseHighLevel = 0.0;
            transientCooldown = 0;
            fastDirectionalLeftPower = 0.0;
            fastDirectionalRightPower = 0.0;
            Array.Clear(startupFramesRemaining);
            // Frequency ownership intentionally survives this hard reset; it has
            // a separate, longer silence lease so very short gaps do not look
            // like frequency reversals. Reset() still clears it fully. The
            // direction-detection state is likewise kept: it has its own neutral
            // lease, and clearing it here would re-open reallocation when a
            // decaying pulse dips below the noise gate in the middle of one
            // continuous lateralized event.
        }

        private void ProcessSample(double left, double right)
        {
            framePower += (left * left + right * right) * 0.5;
            frameSamples++;
            accumulatedTotalLeft += left * left;
            accumulatedTotalRight += right * right;

            double lowLeft = left;
            double highLeft = left;
            double lowRight = right;
            double highRight = right;
            for (int section = 0; section < 2; section++)
            {
                lowLeft = lowPass[0, section].Process(lowLeft);
                highLeft = highPass[0, section].Process(highLeft);
                lowRight = lowPass[1, section].Process(lowRight);
                highRight = highPass[1, section].Process(highRight);
            }

            accumulatedLowLeft += lowLeft * lowLeft;
            accumulatedLowRight += lowRight * lowRight;
            accumulatedHighLeft += highLeft * highLeft;
            accumulatedHighRight += highRight * highRight;
            blockSamples++;
        }

        private PcmRumbleOutput FinishFrame()
        {
            int sampleCount = Math.Max(1, blockSamples);
            double frameRms = Math.Sqrt(framePower / Math.Max(1, frameSamples));
            bool currentFrameSilent = frameRms < NoiseGate * 0.7;
            if (currentFrameSilent)
            {
                silentFrames++;
            }
            else
            {
                silentFrames = 0;
            }
            framePower = 0.0;
            frameSamples = 0;

            double lowNowPower = Math.Max(0.0,
                (accumulatedLowLeft + accumulatedLowRight) / sampleCount * 0.5);
            double highNowPower = Math.Max(0.0,
                (accumulatedHighLeft + accumulatedHighRight) / sampleCount * 0.5);
            double totalNowLeft = Math.Max(0.0, accumulatedTotalLeft / sampleCount);
            double totalNowRight = Math.Max(0.0, accumulatedTotalRight / sampleCount);
            double totalNowPower = Math.Max(0.0, (totalNowLeft + totalNowRight) * 0.5);
            accumulatedLowLeft = accumulatedLowRight = 0.0;
            accumulatedHighLeft = accumulatedHighRight = 0.0;
            accumulatedTotalLeft = accumulatedTotalRight = 0.0;
            blockSamples = 0;

            lowPowerEnvelope = Follow(lowPowerEnvelope, lowNowPower);
            highPowerEnvelope = Follow(highPowerEnvelope, highNowPower);
            totalPowerEnvelope = Follow(totalPowerEnvelope, totalNowPower);
            leftPowerEnvelope = Follow(leftPowerEnvelope, totalNowLeft);
            rightPowerEnvelope = Follow(rightPowerEnvelope, totalNowRight);
            fastLowPower += fastAttack * (lowNowPower - fastLowPower);
            slowLowPower += slowAttack * (lowNowPower - slowLowPower);
            fastHighPower += fastAttack * (highNowPower - fastHighPower);
            slowHighPower += slowAttack * (highNowPower - slowHighPower);
            fastTotalPower += fastAttack * (totalNowPower - fastTotalPower);
            slowTotalPower += slowAttack * (totalNowPower - slowTotalPower);

            // Split the two questions ERM re-authoring must answer: the slow
            // band ratio decides what kind of event this is, while the fast
            // unfiltered envelope decides how much output is needed now.
            double bandPower = Math.Max(lowPowerEnvelope + highPowerEnvelope, 1e-12);
            double totalAmplitude = Math.Sqrt(Math.Max(0.0, totalPowerEnvelope));
            double rawLowShare = Math.Max(0.0, lowPowerEnvelope) / bandPower;
            double lowShare = FrequencyOwnershipShare(rawLowShare, currentFrameSilent);
            double lowTotal = totalAmplitude * lowShare;
            double highTotal = totalAmplitude * (1.0 - lowShare);

            double bandTotal = lowTotal + highTotal + 1e-12;
            lowTotal *= DominanceKeep(lowTotal, bandTotal);
            highTotal *= DominanceKeep(highTotal, bandTotal);

            double leftAmplitude = Math.Sqrt(Math.Max(0.0, leftPowerEnvelope));
            double rightAmplitude = Math.Sqrt(Math.Max(0.0, rightPowerEnvelope));
            double stereoTotal = leftAmplitude + rightAmplitude + 1e-12;
            double stereoAsymmetry = Math.Abs(leftAmplitude - rightAmplitude) / stereoTotal;
            highTotal *= 1.0 + (HighFrequencyOutputGain - 1.0) * (1.0 - stereoAsymmetry);

            double heavy = lowTotal;
            double light = highTotal;

            if (transientCooldown > 0)
            {
                transientCooldown--;
            }

            double lowOnsetPower = Math.Max(0.0, fastLowPower - slowLowPower);
            double highOnsetPower = Math.Max(0.0, fastHighPower - slowHighPower);
            double totalOnsetPower = Math.Max(0.0, fastTotalPower - slowTotalPower);
            double totalOnsetThreshold = Math.Max(0.0006, slowTotalPower * 0.8);
            if (totalOnsetPower > totalOnsetThreshold && transientCooldown == 0)
            {
                double lowEvidence = Math.Max(
                    Math.Sqrt(lowOnsetPower), Math.Sqrt(lowNowPower));
                double highEvidence = Math.Max(
                    Math.Sqrt(highOnsetPower), Math.Sqrt(highNowPower));
                double evidence = lowEvidence + highEvidence + 1e-12;
                double lowFraction = lowEvidence / evidence;
                double highFraction = highEvidence / evidence;

                // Sustained output stays frequency-pure. Stereo position is
                // instead encoded in the attack, where the fast grip motors
                // can communicate side information without turning the whole
                // texture into the wrong timbre. Centered attacks leave the
                // frequency allocation unchanged.
                double leftNowAmplitude = Math.Sqrt(totalNowLeft);
                double rightNowAmplitude = Math.Sqrt(totalNowRight);
                double spatialTotal = leftNowAmplitude + rightNowAmplitude + 1e-12;
                double spatialAsymmetry = Math.Abs(leftNowAmplitude - rightNowAmplitude) / spatialTotal;
                double spatialMix = 0.70 * spatialAsymmetry;
                double spatialLowFraction = leftNowAmplitude / spatialTotal;
                double spatialHighFraction = rightNowAmplitude / spatialTotal;
                lowFraction = (1.0 - spatialMix) * lowFraction + spatialMix * spatialLowFraction;
                highFraction = (1.0 - spatialMix) * highFraction + spatialMix * spatialHighFraction;

                double lowTransient = Math.Sqrt(totalOnsetPower) * lowFraction;
                double highTransient = Math.Sqrt(totalOnsetPower) * highFraction;

                double weaker = Math.Min(lowTransient, highTransient);
                double stronger = Math.Max(lowTransient, highTransient);
                if (stronger > 0.0 && weaker < stronger * MaskRatio)
                {
                    if (lowTransient < highTransient)
                    {
                        lowTransient = 0.0;
                    }
                    else
                    {
                        highTransient = 0.0;
                    }
                }

                pulseLowLevel = Math.Min(1.0, lowTransient * PulseGain);
                pulseHighLevel = Math.Min(1.0, highTransient * PulseGain);
                pulseAgeMs = 0.0;
                pulseActive = true;
                transientCooldown = 6;
            }

            if (pulseActive)
            {
                double shape = pulseAgeMs < 8.0 ?
                    1.0 : Math.Exp(-(pulseAgeMs - 8.0) / 11.0);
                heavy += pulseLowLevel * shape;
                light += pulseHighLevel * shape;
                pulseAgeMs += FrameMs;
                if (pulseAgeMs > 42.0)
                {
                    pulseActive = false;
                }
            }

            // Sustained output is frequency-pure, and attack-time stereo mixing
            // only engages on energetic onsets. Continuous lateralized content
            // (stereo sweeps, panned skill effects) rarely re-triggers onsets,
            // so it would render with no directional expression at all. While a
            // lateralized side is confirmed, redistribute the existing output
            // energy toward the side-matched motor instead: total output energy
            // is conserved, centered content is never touched, and loud
            // continuous textures need no headroom they do not have.
            fastDirectionalLeftPower += directionalAttack * (totalNowLeft - fastDirectionalLeftPower);
            fastDirectionalRightPower += directionalAttack * (totalNowRight - fastDirectionalRightPower);
            double directionalLeft = Math.Sqrt(Math.Max(0.0, fastDirectionalLeftPower));
            double directionalRight = Math.Sqrt(Math.Max(0.0, fastDirectionalRightPower));
            double directionalTotal = directionalLeft + directionalRight + 1e-12;
            double signedAsymmetry = (directionalLeft - directionalRight) / directionalTotal;

            int observedSide = 0;
            if (signedAsymmetry > DirectionalThreshold)
            {
                observedSide = 1;
            }
            else if (signedAsymmetry < -DirectionalThreshold)
            {
                observedSide = -1;
            }
            // Near-silent frames carry no reliable direction evidence: the
            // leading edge of an event can be one or two quantization steps in
            // a single channel and would otherwise read as fully lateralized.
            if (currentFrameSilent ||
                directionalLeft + directionalRight < DirectionalMinimumAmplitude)
            {
                observedSide = 0;
            }

            if (observedSide != 0 && observedSide == directionCandidate)
            {
                directionCount++;
            }
            else if (observedSide != 0)
            {
                directionCandidate = observedSide;
                directionCount = 1;
            }
            else
            {
                directionCandidate = 0;
                directionCount = 0;
            }

            if (directionCandidate != 0 && directionCount >= DirectionalConfirmFrames)
            {
                directionSide = directionCandidate;
            }
            if (observedSide != 0)
            {
                directionNeutralFrames = 0;
            }
            else
            {
                directionNeutralFrames++;
                if (directionNeutralFrames >= DirectionalNeutralLeaseFrames)
                {
                    directionSide = 0;
                }
            }

            if (directionSide != 0 && DirectionalReallocationStrength > 0.0)
            {
                // Scale by live lateralization evidence: centered input carries no
                // direction to express, even while the neutral lease keeps the
                // confirmed side alive for brief dips in ongoing lateralized content.
                double evidence = Math.Min(1.0, Math.Abs(signedAsymmetry) / DirectionalThreshold);
                double weight = Math.Min(1.0, Math.Max(0.0, DirectionalReallocationStrength)) * evidence;
                double energy = heavy + light;
                double targetHeavy = energy * directionalLeft / directionalTotal;
                double targetLight = energy * directionalRight / directionalTotal;
                if (energy > 1e-12)
                {
                    // Directional transfer, never replacement: reallocation only
                    // moves energy toward the confirmed grip. When frequency routing
                    // already favors that grip at least as much as the stereo
                    // balance does, the frequency split stands — otherwise panning
                    // toward a grip would paradoxically weaken it.
                    if (directionSide > 0)
                    {
                        targetHeavy = Math.Max(targetHeavy, heavy);
                        targetLight = energy - targetHeavy;
                    }
                    else
                    {
                        targetLight = Math.Max(targetLight, light);
                        targetHeavy = energy - targetLight;
                    }
                }
                heavy += (targetHeavy - heavy) * weight;
                light += (targetLight - light) * weight;
            }

            if (silentFrames > OwnerSilenceResetFrames)
            {
                frequencyOwner = 0;
                frequencyOwnerCount = 0;
                frequencyOwnerCandidate = 0;
            }

            if (silentFrames >= 2)
            {
                if (silentFrames == 2)
                {
                    ClearEnergyState();
                }
                MapMotor(0.0, 0);
                MapMotor(0.0, 1);
                return new PcmRumbleOutput(0, 0);
            }

            return new PcmRumbleOutput(MapMotor(heavy, 0), MapMotor(light, 1));
        }

        private double FrequencyOwnershipShare(double rawLowShare, bool currentFrameSilent)
        {
            double ClampToOwner(double share)
            {
                // A decisive opposite spectrum is a real migration, not noise;
                // keep the clamp only for ambiguous band evidence.
                bool clearOpposite = (frequencyOwner > 0 && 1.0 - share > OwnerClearOppositeShare) ||
                    (frequencyOwner < 0 && share > OwnerClearOppositeShare);
                if (clearOpposite)
                {
                    return share;
                }
                if (frequencyOwner > 0)
                {
                    return Math.Max(share, 0.5 + OwnerClampMargin);
                }
                if (frequencyOwner < 0)
                {
                    return Math.Min(share, 0.5 - OwnerClampMargin);
                }
                return share;
            }

            // A silent input frame contains no new frequency evidence, even
            // when the release envelope is still decaying from an earlier loud
            // frame. Do not award or retain pending confirmation votes from
            // silence; an established owner may still shape a strong release tail.
            if (currentFrameSilent)
            {
                frequencyOwnerCandidate = 0;
                frequencyOwnerCount = 0;
            }

            // Very quiet input may still be audible, even though it is not
            // reliable enough to create or migrate the stored owner. Leave the
            // ownership state unchanged, but do not force that input or its
            // release tail onto the previous owner's motor.
            if (Math.Sqrt(Math.Max(0.0, totalPowerEnvelope)) < OwnerMinimumAmplitude)
            {
                return rawLowShare;
            }

            if (currentFrameSilent)
            {
                return ClampToOwner(rawLowShare);
            }

            double highShare = 1.0 - rawLowShare;
            int candidate = frequencyOwner;
            if (frequencyOwner > 0 && highShare > OwnerSwitchShare)
            {
                candidate = -1;
            }
            else if (frequencyOwner < 0 && rawLowShare > OwnerSwitchShare)
            {
                candidate = 1;
            }

            if (frequencyOwner == 0)
            {
                int entering = 0;
                if (rawLowShare > OwnerEnterShare)
                {
                    entering = 1;
                }
                else if (highShare > OwnerEnterShare)
                {
                    entering = -1;
                }

                if (entering == 0)
                {
                    frequencyOwnerCandidate = 0;
                    frequencyOwnerCount = 0;
                }
                else if (entering == frequencyOwnerCandidate)
                {
                    frequencyOwnerCount++;
                }
                else
                {
                    frequencyOwnerCandidate = entering;
                    frequencyOwnerCount = 1;
                }

                if (frequencyOwnerCandidate != 0 && frequencyOwnerCount >= OwnerEnterConfirmFrames)
                {
                    frequencyOwner = frequencyOwnerCandidate;
                    frequencyOwnerCandidate = 0;
                    frequencyOwnerCount = 0;
                }
            }
            else if (candidate != frequencyOwner && candidate != 0)
            {
                frequencyOwnerCount++;
                if (frequencyOwnerCount >= OwnerSwitchConfirmFrames)
                {
                    frequencyOwner = candidate;
                    frequencyOwnerCount = 0;
                }
            }
            else
            {
                frequencyOwnerCount = 0;
            }

            return ClampToOwner(rawLowShare);
        }

        private double Follow(double current, double target)
        {
            double coefficient = target > current ? attack : release;
            return current + (target - current) * coefficient;
        }

        private byte MapMotor(double value, int motor)
        {
            if (value < NoiseGate)
            {
                previousCommand[motor] = 0.0;
                offFrames[motor]++;
                startupFramesRemaining[motor] = 0;
                QueueMotorModelCommand(motor, 0.0);
                return 0;
            }

            double normalized = Math.Min(1.0, Math.Max(0.0, value * Gain));
            normalized = Math.Pow(normalized, motor == 1 ? LightOutputGamma : Gamma);
            double floor = motor == 0 ? 0.105 : 0.085;
            double startup = motor == 0 ? 0.28 : 0.20;
            if (normalized > 0.0 && normalized < floor)
            {
                normalized = floor;
            }
            if (previousCommand[motor] == 0.0 && offFrames[motor] >= 2)
            {
                startupFramesRemaining[motor] = 2;
            }
            if (startupFramesRemaining[motor] > 0)
            {
                normalized = Math.Max(normalized, startup);
                startupFramesRemaining[motor]--;
            }

            double modelError = Math.Max(0.0, normalized - motorModelSpeed[motor]);
            normalized = Math.Min(1.0, normalized + FeedforwardGain * modelError);
            double modelOverspeed = Math.Max(0.0, motorModelSpeed[motor] - normalized);
            normalized = Math.Max(0.0, normalized - BrakeGain * modelOverspeed);
            previousCommand[motor] = normalized;
            offFrames[motor] = 0;
            QueueMotorModelCommand(motor, normalized);
            return (byte)Math.Round(Math.Clamp(normalized, 0.0, 1.0) * byte.MaxValue);
        }

        // Motor compensation must follow the command that actually drove the
        // motors. The compositor can replace the pending PCM-only command
        // with the composited command before the model advances one frame.
        internal void ObserveCompositedMotorCommand(byte heavySlow, byte lightFast)
        {
            if (!motorModelUpdatePending)
            {
                return;
            }

            pendingMotorModelCommand[0] = heavySlow / (double)byte.MaxValue;
            pendingMotorModelCommand[1] = lightFast / (double)byte.MaxValue;
            FinalizePendingMotorModelStep();
        }

        private void QueueMotorModelCommand(int motor, double command)
        {
            pendingMotorModelCommand[motor] = command;
            motorModelUpdatePending = true;
        }

        private void FinalizePendingMotorModelStep()
        {
            if (!motorModelUpdatePending)
            {
                return;
            }

            UpdateMotorModel(0, pendingMotorModelCommand[0]);
            UpdateMotorModel(1, pendingMotorModelCommand[1]);
            Array.Clear(pendingMotorModelCommand);
            motorModelUpdatePending = false;
        }

        private void UpdateMotorModel(int motor, double command)
        {
            double tauSeconds = motor == 0 ? 0.040 : 0.020;
            double coefficient = 1.0 - Math.Exp(-(FrameMs / 1000.0) / tauSeconds);
            motorModelSpeed[motor] += (command - motorModelSpeed[motor]) * coefficient;
        }

        private static double DominanceKeep(double value, double total)
        {
            double fraction = value / total;
            return Math.Clamp((fraction - 0.08) / (0.18 - 0.08), 0.0, 1.0);
        }

        private sealed class BiquadFilter
        {
            private readonly double b0;
            private readonly double b1;
            private readonly double b2;
            private readonly double a1;
            private readonly double a2;
            private double z1;
            private double z2;

            private BiquadFilter(double b0, double b1, double b2,
                double a1, double a2)
            {
                this.b0 = b0;
                this.b1 = b1;
                this.b2 = b2;
                this.a1 = a1;
                this.a2 = a2;
            }

            public static BiquadFilter CreateLowPass(double cutoffHz, double sampleRate)
            {
                Coefficients(cutoffHz, sampleRate, false,
                    out double b0, out double b1, out double b2,
                    out double a1, out double a2);
                return new BiquadFilter(b0, b1, b2, a1, a2);
            }

            public static BiquadFilter CreateHighPass(double cutoffHz, double sampleRate)
            {
                Coefficients(cutoffHz, sampleRate, true,
                    out double b0, out double b1, out double b2,
                    out double a1, out double a2);
                return new BiquadFilter(b0, b1, b2, a1, a2);
            }

            public double Process(double input)
            {
                double output = b0 * input + z1;
                z1 = b1 * input - a1 * output + z2;
                z2 = b2 * input - a2 * output;
                return output;
            }

            public void Reset()
            {
                z1 = 0.0;
                z2 = 0.0;
            }

            private static void Coefficients(double cutoffHz, double sampleRate, bool highPass,
                out double b0, out double b1, out double b2,
                out double a1, out double a2)
            {
                double omega = 2.0 * Math.PI * cutoffHz / sampleRate;
                double sine = Math.Sin(omega);
                double cosine = Math.Cos(omega);
                double alpha = sine / (2.0 * Math.Sqrt(0.5));
                double a0 = 1.0 + alpha;
                double cosineTerm = highPass ? 1.0 + cosine : 1.0 - cosine;
                b0 = cosineTerm * 0.5 / a0;
                b1 = (highPass ? -cosineTerm : cosineTerm) / a0;
                b2 = b0;
                a1 = -2.0 * cosine / a0;
                a2 = (1.0 - alpha) / a0;
            }
        }
    }
}
