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

        private const double CrossoverHz = 90.0;
        private const double FrameMs = SamplesPerChannelPerFrame * 1000.0 / SampleRate;
        private const double NoiseGate = 0.004;
        private const double Gain = 2.0;
        private const double Gamma = 0.65;
        private const int EnergyWindow = 3;

        private readonly BiquadFilter[] lowPass;
        private readonly BiquadFilter[] highPass;
        private readonly double[] lowHistoryLeft = new double[EnergyWindow];
        private readonly double[] lowHistoryRight = new double[EnergyWindow];
        private readonly double[] highHistoryLeft = new double[EnergyWindow];
        private readonly double[] highHistoryRight = new double[EnergyWindow];
        private readonly double[] totalHistoryLeft = new double[EnergyWindow];
        private readonly double[] totalHistoryRight = new double[EnergyWindow];
        private readonly double[] previousCommand = new double[2];
        private readonly int[] offFrames = new int[2];

        private readonly double attack;
        private readonly double release;
        private readonly double slowAttack;
        private readonly double fastAttack;

        private double accumulatedLowLeft;
        private double accumulatedLowRight;
        private double accumulatedHighLeft;
        private double accumulatedHighRight;
        private double accumulatedTotalLeft;
        private double accumulatedTotalRight;
        private double framePower;
        private int frameSamples;
        private int blockSamples;
        private int energyHistoryIndex;
        private int energyHistoryCount;
        private int silentFrames;

        private double lowPowerEnvelope;
        private double highPowerEnvelope;
        private double leftPowerEnvelope;
        private double rightPowerEnvelope;
        private double fastPower;
        private double slowPower;
        private bool pulseActive;
        private double pulseAgeMs;
        private double pulseLevel;
        private int transientCooldown;

        public DualSensePcmRumbleConverter()
        {
            lowPass = new[]
            {
                BiquadFilter.CreateLowPass(CrossoverHz, SampleRate),
                BiquadFilter.CreateLowPass(CrossoverHz, SampleRate),
            };
            highPass = new[]
            {
                BiquadFilter.CreateHighPass(CrossoverHz, SampleRate),
                BiquadFilter.CreateHighPass(CrossoverHz, SampleRate),
            };
            attack = 1.0 - Math.Exp(-FrameMs / 6.0);
            release = 1.0 - Math.Exp(-FrameMs / 25.0);
            slowAttack = 1.0 - Math.Exp(-FrameMs / 55.0);
            fastAttack = 1.0 - Math.Exp(-FrameMs / 4.0);
        }

        public PcmRumbleOutput ProcessInterleavedFrame(ReadOnlySpan<byte> frame)
        {
            if (frame.Length != InterleavedFrameLength)
            {
                throw new ArgumentException(
                    "A DualSense haptics frame must contain 32 interleaved stereo samples.",
                    nameof(frame));
            }

            for (int sample = 0; sample < SamplesPerChannelPerFrame; sample++)
            {
                double left = unchecked((sbyte)frame[sample * 2]) / 128.0;
                double right = unchecked((sbyte)frame[sample * 2 + 1]) / 128.0;
                ProcessSample(left, right);
            }

            return FinishFrame();
        }

        public void Reset()
        {
            foreach (BiquadFilter filter in lowPass) filter.Reset();
            foreach (BiquadFilter filter in highPass) filter.Reset();
            Array.Clear(lowHistoryLeft);
            Array.Clear(lowHistoryRight);
            Array.Clear(highHistoryLeft);
            Array.Clear(highHistoryRight);
            Array.Clear(totalHistoryLeft);
            Array.Clear(totalHistoryRight);
            Array.Clear(previousCommand);
            Array.Clear(offFrames);
            accumulatedLowLeft = accumulatedLowRight = 0.0;
            accumulatedHighLeft = accumulatedHighRight = 0.0;
            accumulatedTotalLeft = accumulatedTotalRight = 0.0;
            framePower = 0.0;
            frameSamples = 0;
            blockSamples = 0;
            energyHistoryIndex = 0;
            energyHistoryCount = 0;
            silentFrames = 0;
            lowPowerEnvelope = 0.0;
            highPowerEnvelope = 0.0;
            leftPowerEnvelope = 0.0;
            rightPowerEnvelope = 0.0;
            fastPower = 0.0;
            slowPower = 0.0;
            pulseActive = false;
            pulseAgeMs = 0.0;
            pulseLevel = 0.0;
            transientCooldown = 0;
        }

        private void ProcessSample(double left, double right)
        {
            framePower += (left * left + right * right) * 0.5;
            frameSamples++;
            accumulatedTotalLeft += left * left;
            accumulatedTotalRight += right * right;

            double lowLeft = lowPass[0].Process(left);
            double lowRight = lowPass[1].Process(right);
            double highLeft = highPass[0].Process(left);
            double highRight = highPass[1].Process(right);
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
            if (frameRms < NoiseGate * 0.7)
            {
                silentFrames++;
            }
            else
            {
                silentFrames = 0;
            }
            framePower = 0.0;
            frameSamples = 0;

            double lowNowLeft = accumulatedLowLeft / sampleCount;
            double lowNowRight = accumulatedLowRight / sampleCount;
            double highNowLeft = accumulatedHighLeft / sampleCount;
            double highNowRight = accumulatedHighRight / sampleCount;
            double totalNowLeft = accumulatedTotalLeft / sampleCount;
            double totalNowRight = accumulatedTotalRight / sampleCount;
            PushEnergyHistory(lowNowLeft, lowNowRight,
                highNowLeft, highNowRight,
                totalNowLeft, totalNowRight);

            double lowPower = Math.Max(0.0,
                (Mean(lowHistoryLeft, energyHistoryCount) +
                    Mean(lowHistoryRight, energyHistoryCount)) * 0.5);
            double highPower = Math.Max(0.0,
                (Mean(highHistoryLeft, energyHistoryCount) +
                    Mean(highHistoryRight, energyHistoryCount)) * 0.5);
            double leftPower = Math.Max(0.0, Mean(totalHistoryLeft, energyHistoryCount));
            double rightPower = Math.Max(0.0, Mean(totalHistoryRight, energyHistoryCount));
            double totalPower = Math.Max(0.0, (totalNowLeft + totalNowRight) * 0.5);
            accumulatedLowLeft = accumulatedLowRight = 0.0;
            accumulatedHighLeft = accumulatedHighRight = 0.0;
            accumulatedTotalLeft = accumulatedTotalRight = 0.0;
            blockSamples = 0;

            lowPowerEnvelope = Follow(lowPowerEnvelope, lowPower);
            highPowerEnvelope = Follow(highPowerEnvelope, highPower);
            leftPowerEnvelope = Follow(leftPowerEnvelope, leftPower);
            rightPowerEnvelope = Follow(rightPowerEnvelope, rightPower);
            fastPower += fastAttack * (totalPower - fastPower);
            slowPower += slowAttack * (totalPower - slowPower);

            double lowTotal = Math.Sqrt(Math.Max(0.0, lowPowerEnvelope));
            double highTotal = Math.Sqrt(Math.Max(0.0, highPowerEnvelope));
            double leftTotal = Math.Sqrt(Math.Max(0.0, leftPowerEnvelope));
            double rightTotal = Math.Sqrt(Math.Max(0.0, rightPowerEnvelope));

            double bandTotal = lowTotal + highTotal + 1e-12;
            lowTotal *= DominanceKeep(lowTotal, bandTotal);
            highTotal *= DominanceKeep(highTotal, bandTotal);

            double heavy = lowTotal * 0.98 + highTotal * 0.02;
            double light = highTotal * 0.98 + lowTotal * 0.02;

            double spatialDenominator = leftTotal + rightTotal + 1e-9;
            double spatialStrength = Math.Abs(leftTotal - rightTotal) / spatialDenominator;
            double spatialMix = Math.Min(0.55, 0.65 * spatialStrength);
            heavy = (1.0 - spatialMix) * heavy + spatialMix * leftTotal;
            light = (1.0 - spatialMix) * light + spatialMix * rightTotal;

            double transientAmplitude = Math.Sqrt(Math.Max(0.0, fastPower - slowPower));
            if (transientCooldown > 0)
            {
                transientCooldown--;
            }
            double onsetPower = Math.Max(0.0, fastPower - slowPower);
            double onsetThreshold = Math.Max(0.0006, slowPower * 0.8);
            if (onsetPower > onsetThreshold && transientCooldown == 0)
            {
                pulseLevel = Math.Min(1.0, transientAmplitude * 2.2);
                pulseAgeMs = 0.0;
                pulseActive = true;
                transientCooldown = 6;
            }
            if (pulseActive)
            {
                double shape = pulseAgeMs < 18.0 ?
                    1.0 : Math.Exp(-(pulseAgeMs - 18.0) / 12.0);
                heavy += pulseLevel * shape * 0.18;
                light += pulseLevel * shape * 0.55;
                pulseAgeMs += FrameMs;
                if (pulseAgeMs > 48.0)
                {
                    pulseActive = false;
                }
            }

            if (silentFrames >= 2)
            {
                lowPowerEnvelope *= 0.2;
                highPowerEnvelope *= 0.2;
                leftPowerEnvelope *= 0.2;
                rightPowerEnvelope *= 0.2;
                fastPower *= 0.2;
                slowPower *= 0.2;
                pulseActive = false;
                pulseLevel = 0.0;
                MapMotor(0.0, 0);
                MapMotor(0.0, 1);
                return new PcmRumbleOutput(0, 0);
            }

            return new PcmRumbleOutput(MapMotor(heavy, 0), MapMotor(light, 1));
        }

        private void PushEnergyHistory(
            double lowLeft, double lowRight,
            double highLeft, double highRight,
            double totalLeft, double totalRight)
        {
            int index = energyHistoryIndex;
            lowHistoryLeft[index] = lowLeft;
            lowHistoryRight[index] = lowRight;
            highHistoryLeft[index] = highLeft;
            highHistoryRight[index] = highRight;
            totalHistoryLeft[index] = totalLeft;
            totalHistoryRight[index] = totalRight;
            energyHistoryIndex = (index + 1) % EnergyWindow;
            if (energyHistoryCount < EnergyWindow)
            {
                energyHistoryCount++;
            }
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
                return 0;
            }

            double normalized = Math.Min(1.0, Math.Max(0.0, value * Gain));
            normalized = Math.Pow(normalized, Gamma);
            double floor = motor == 0 ? 0.105 : 0.085;
            double startup = motor == 0 ? 0.28 : 0.20;
            if (normalized > 0.0 && normalized < floor)
            {
                normalized = floor;
            }
            if (previousCommand[motor] == 0.0 && offFrames[motor] >= 2)
            {
                normalized = Math.Max(normalized, startup);
            }
            previousCommand[motor] = normalized;
            offFrames[motor] = 0;
            return (byte)Math.Round(Math.Clamp(normalized, 0.0, 1.0) * byte.MaxValue);
        }

        private static double DominanceKeep(double value, double total)
        {
            double fraction = value / total;
            return Math.Clamp((fraction - 0.08) / (0.18 - 0.08), 0.0, 1.0);
        }

        private static double Mean(double[] values, int count)
        {
            double sum = 0.0;
            for (int index = 0; index < count; index++)
            {
                sum += values[index];
            }
            return count == 0 ? 0.0 : sum / count;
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
