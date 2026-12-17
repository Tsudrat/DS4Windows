using System;
using System.Diagnostics;

namespace DS4Windows.Haptics
{
    internal readonly struct RumbleComposition
    {
        internal RumbleComposition(byte lightFast, byte heavySlow,
            bool pcmLeaseActive, bool published)
        {
            LightFast = lightFast;
            HeavySlow = heavySlow;
            PcmLeaseActive = pcmLeaseActive;
            Published = published;
        }

        internal byte LightFast { get; }
        internal byte HeavySlow { get; }
        internal bool PcmLeaseActive { get; }
        internal bool Published { get; }
    }

    /// <summary>
    /// Owns the two lifetimes that feed a conventional two-motor controller:
    /// retained compatibility rumble and the bounded lease represented by
    /// arriving DualSense PCM frames. All intentional motor publications for
    /// that target pass through this object so expiry cannot diverge from the
    /// deduplication cache.
    /// </summary>
    /// <remarks>
    /// Physical target ownership is ordered by binding revision independently
    /// of stream generation, so delayed feedback cannot move ownership back
    /// to a controller rebound while that feedback was in flight.
    /// Device-local auto-stop is deliberately not observed as a state input:
    /// scalar feedback cannot distinguish a fresh identical command from a
    /// repeated retained one. Until the device exposes an explicit stop
    /// signal, repeated identical levels are not restarted.
    /// <see cref="InvalidatePublication"/> is the seam for that future signal.
    /// </remarks>
    internal sealed class DualSenseRumbleCompositor
    {
        internal const int PcmLeaseExpiryMilliseconds = 50;

        internal delegate bool RumblePublicationHandler(object target,
            int targetIndex, byte lightFast, byte heavySlow,
            bool leaseRetirement);

        private readonly object sync = new();
        private readonly DualSensePcmRumbleConverter converter = new();
        private readonly RumblePublicationHandler publishRumble;
        private readonly Action pcmLeaseArmed;
        private readonly Func<long> getTimestamp;
        private readonly Func<long, double> getElapsedMilliseconds;

        private object target;
        private int targetIndex = -1;
        private long streamGeneration;
        private long targetBindingRevision;
        private byte compatibilityLightFast;
        private byte compatibilityHeavySlow;
        private byte pcmLightFast;
        private byte pcmHeavySlow;
        private bool pcmLeaseActive;
        private long pcmLastFrameTimestamp;
        private byte publishedLightFast;
        private byte publishedHeavySlow;
        private bool publicationKnown;

        internal DualSenseRumbleCompositor(
            RumblePublicationHandler publishRumble,
            Action pcmLeaseArmed)
            : this(publishRumble, pcmLeaseArmed,
                Stopwatch.GetTimestamp,
                timestamp => Stopwatch.GetElapsedTime(timestamp).TotalMilliseconds)
        {
        }

        internal DualSenseRumbleCompositor(
            RumblePublicationHandler publishRumble,
            Action pcmLeaseArmed,
            Func<long> getTimestamp,
            Func<long, double> getElapsedMilliseconds)
        {
            this.publishRumble = publishRumble ??
                throw new ArgumentNullException(nameof(publishRumble));
            this.pcmLeaseArmed = pcmLeaseArmed;
            this.getTimestamp = getTimestamp ??
                throw new ArgumentNullException(nameof(getTimestamp));
            this.getElapsedMilliseconds = getElapsedMilliseconds ??
                throw new ArgumentNullException(nameof(getElapsedMilliseconds));
        }

        internal RumbleComposition Apply(object nextTarget,
            int nextTargetIndex, long nextStreamGeneration,
            long nextTargetBindingRevision,
            byte compatibilityLightFast, byte compatibilityHeavySlow,
            ReadOnlySpan<byte> pcmFrame, bool legacyBox16Quantization = true)
        {
            ArgumentNullException.ThrowIfNull(nextTarget);

            lock (sync)
            {
                if (nextStreamGeneration < streamGeneration ||
                    nextTargetBindingRevision < targetBindingRevision)
                {
                    return CurrentCompositionLocked();
                }

                PrepareTargetLocked(nextTarget, nextTargetIndex,
                    nextStreamGeneration, nextTargetBindingRevision);
                this.compatibilityLightFast = compatibilityLightFast;
                this.compatibilityHeavySlow = compatibilityHeavySlow;

                if (pcmFrame.Length != 0)
                {
                    bool wasLeaseActive = pcmLeaseActive;
                    PcmRumbleOutput output =
                        converter.ProcessInterleavedFrame(pcmFrame, legacyBox16Quantization);
                    pcmLightFast = output.LightFast;
                    pcmHeavySlow = output.HeavySlow;
                    // The lease represents media arrival, not merely a
                    // nonzero motor level. Even silent frames must keep the
                    // deadline alive so a later gap resets converter state.
                    pcmLeaseActive = true;
                    pcmLastFrameTimestamp = getTimestamp();
                    if (!wasLeaseActive)
                    {
                        pcmLeaseArmed?.Invoke();
                    }
                }

                return PublishLocked();
            }
        }

        internal bool RetireExpiredPcmLease()
        {
            lock (sync)
            {
                if (!pcmLeaseActive || pcmLastFrameTimestamp == 0 ||
                    getElapsedMilliseconds(pcmLastFrameTimestamp) <
                    PcmLeaseExpiryMilliseconds)
                {
                    return false;
                }

                ClearPcmLeaseLocked();
                PublishLocked(leaseRetirement: true);
                return true;
            }
        }

        internal void RetirePcmLease()
        {
            lock (sync)
            {
                RetirePcmLeaseLocked();
            }
        }

        internal void Retarget(object nextTarget, int nextTargetIndex,
            long nextTargetBindingRevision)
        {
            lock (sync)
            {
                if (ReferenceEquals(target, nextTarget) &&
                    targetIndex == nextTargetIndex &&
                    targetBindingRevision == nextTargetBindingRevision)
                {
                    return;
                }

                ReleaseTargetLocked();
                ClearPcmLeaseLocked();
                target = nextTarget;
                targetIndex = nextTargetIndex;
                targetBindingRevision = nextTargetBindingRevision;
            }
        }

        internal int GetPcmLeaseExpiryWaitMilliseconds(int fallbackMilliseconds)
        {
            lock (sync)
            {
                if (!pcmLeaseActive || pcmLastFrameTimestamp == 0)
                {
                    return fallbackMilliseconds;
                }

                double remaining = PcmLeaseExpiryMilliseconds -
                    getElapsedMilliseconds(pcmLastFrameTimestamp);
                if (remaining <= 1.0)
                {
                    return 1;
                }
                if (remaining >= fallbackMilliseconds)
                {
                    return fallbackMilliseconds;
                }
                return (int)Math.Ceiling(remaining);
            }
        }

        internal void InvalidatePublication()
        {
            lock (sync)
            {
                publicationKnown = false;
            }
        }

        internal void Reset()
        {
            lock (sync)
            {
                target = null;
                targetIndex = -1;
                streamGeneration = 0;
                targetBindingRevision = 0;
                compatibilityLightFast = 0;
                compatibilityHeavySlow = 0;
                publishedLightFast = 0;
                publishedHeavySlow = 0;
                publicationKnown = false;
                ClearPcmLeaseLocked();
            }
        }

        private void PrepareTargetLocked(object nextTarget,
            int nextTargetIndex, long nextStreamGeneration,
            long nextTargetBindingRevision)
        {
            bool sameTarget = ReferenceEquals(target, nextTarget) &&
                targetIndex == nextTargetIndex;
            bool sameOwnership = sameTarget &&
                targetBindingRevision == nextTargetBindingRevision;
            if (sameOwnership && streamGeneration == nextStreamGeneration)
            {
                return;
            }

            bool targetChanged = !sameOwnership;
            if (targetChanged)
            {
                ReleaseTargetLocked();
            }
            // A same-target generation transition is completed by the current
            // Apply call. Updating its compatibility state before the single
            // publication avoids replaying the previous floor.
            ClearPcmLeaseLocked();

            target = nextTarget;
            targetIndex = nextTargetIndex;
            streamGeneration = nextStreamGeneration;
            targetBindingRevision = nextTargetBindingRevision;
            if (targetChanged)
            {
                publicationKnown = false;
            }
        }

        private void ReleaseTargetLocked()
        {
            if (target != null && targetIndex >= 0 && publicationKnown &&
                (publishedLightFast != 0 || publishedHeavySlow != 0))
            {
                publishRumble(target, targetIndex, 0, 0,
                    leaseRetirement: true);
            }
            publicationKnown = false;
        }

        private void RetirePcmLeaseLocked()
        {
            bool hadActiveLease = pcmLeaseActive;
            ClearPcmLeaseLocked();
            if (hadActiveLease)
            {
                PublishLocked(leaseRetirement: true);
            }
        }

        private void ClearPcmLeaseLocked()
        {
            converter.Reset();
            pcmLightFast = 0;
            pcmHeavySlow = 0;
            pcmLeaseActive = false;
            pcmLastFrameTimestamp = 0;
        }

        private RumbleComposition CurrentCompositionLocked()
        {
            (byte lightFast, byte heavySlow) = EffectiveLevelsLocked();
            return new RumbleComposition(lightFast, heavySlow,
                pcmLeaseActive, published: false);
        }

        private (byte LightFast, byte HeavySlow) EffectiveLevelsLocked()
        {
            byte effectiveLightFast = compatibilityLightFast;
            byte effectiveHeavySlow = compatibilityHeavySlow;
            if (pcmLeaseActive)
            {
                effectiveLightFast = Math.Max(effectiveLightFast, pcmLightFast);
                effectiveHeavySlow = Math.Max(effectiveHeavySlow, pcmHeavySlow);
            }
            return (effectiveLightFast, effectiveHeavySlow);
        }

        private RumbleComposition PublishLocked(bool leaseRetirement = false)
        {
            (byte effectiveLightFast, byte effectiveHeavySlow) =
                EffectiveLevelsLocked();
            bool changed = !publicationKnown ||
                publishedLightFast != effectiveLightFast ||
                publishedHeavySlow != effectiveHeavySlow;
            bool published = false;
            if (changed && target != null && targetIndex >= 0 &&
                publishRumble(target, targetIndex,
                    effectiveLightFast, effectiveHeavySlow, leaseRetirement))
            {
                publishedLightFast = effectiveLightFast;
                publishedHeavySlow = effectiveHeavySlow;
                publicationKnown = true;
                published = true;
            }

            if (publicationKnown)
            {
                converter.ObserveCompositedMotorCommand(
                    publishedHeavySlow, publishedLightFast);
            }

            return new RumbleComposition(effectiveLightFast,
                effectiveHeavySlow, pcmLeaseActive, published);
        }
    }
}
