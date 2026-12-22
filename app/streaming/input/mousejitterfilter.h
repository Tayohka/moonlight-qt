#pragma once

#include <cstdint>
#include <cmath>

// Micro-jitter filter for the SDL mouse path.
//
// Trackpads (e.g. the Steam Deck pads via Steam Input) report the contact
// centroid, so a resting finger produces a stream of +/-1-2 px motion
// events, and pressing the pad to click shifts the centroid and hops the
// cursor at the exact moment of the click. Locally this is invisible
// (compositor smoothing, no network), but streamed 1:1 it makes the host
// cursor tremble and precision clicking unreliable.
//
// The first version of this filter accumulated sub-threshold motion and
// flushed it after a 120 ms timeout. On-device testing showed that
// degrades over a long hold: contact-patch creep is biased, so every
// timeout flushed another small net step and the cursor slowly wandered
// for as long as the finger rested. A timeout flush defeats the
// deadzone given enough time, so there is no timeout flush anymore.
//
// Instead this is a rate gate built on a leaky accumulator:
//
//  - Holding state: deltas feed an accumulator that decays exponentially
//    (half-life ~220 ms, time constant tau ~317 ms). Oscillation cancels
//    in the vector sum, and sustained motion at rate v only builds the
//    accumulator up to v*tau. It reaches the threshold T only if
//    v > T/tau, so creep below that rate is suppressed indefinitely --
//    zero sent over an arbitrarily long hold, not just delayed. At the
//    5 px strength Taylor uses, the critical rate is ~16 px/s: 8-10 px/s
//    creep settles at ~3 px of accumulator and never sends, while a
//    deliberate 25 px/s aim crosses in ~0.3 s and 30 px/s in ~0.24 s.
//  - Moving state: once the accumulator crosses the threshold, the
//    accumulated motion is sent and subsequent deltas pass through 1:1
//    (absolute positions are sent exactly), so deliberate movement is
//    lossless after the initial trigger. The state exits when the
//    decayed accumulator falls below half the threshold, i.e. the rate
//    drops under ~8 px/s at 5 px strength (hysteresis: enter above
//    ~16 px/s, exit below ~8 px/s), checked lazily on the next event
//    after decay -- no timer needed, since nothing is ever flushed by
//    time alone.
//  - Absolute mode uses the same gate, fed by position deltas. While
//    holding, sub-threshold offsets from the last sent position are
//    absorbed (the anchor does not creep-step); a deliberate movement
//    that crosses the gate sends the exact current position. Tradeoff:
//    a sub-threshold nudge (< T px) that stops never lands, because it
//    is indistinguishable from creep. Lower strength if that matters
//    more than hold stability.
//  - Click stabilization: a button press discards held motion and exits
//    the moving state, so the click lands at the last sent cursor
//    position. For 60 ms after the press, sub-threshold motion (the
//    contact-patch hop) is discarded rather than accumulated; motion
//    that reaches the threshold still sends, so drags work after losing
//    at most a threshold-sized start.
//
// Fast motion is sent in the same event it arrives in: a single batch
// larger than the threshold crosses the gate immediately with the full
// delta. Disabled, everything passes through exactly as before.
//
// Pure logic with caller-supplied timestamps (milliseconds, wrap-safe
// for uint32 tick counters) so it can be unit tested standalone. The
// caller owns locking and actually sending the results.
class MouseJitterFilter
{
public:
    struct RelativeResult {
        bool send = false;
        int dx = 0;
        int dy = 0;
    };

    struct AbsoluteResult {
        bool send = false;
        int x = 0;
        int y = 0;
        int width = 0;
        int height = 0;
    };

    // Accumulator decay half-life. tau = halfLife / ln(2) ~ 317 ms.
    // Critical rate = threshold / tau (~16 px/s at 5 px, ~13 px/s at
    // 4 px, ~9 px/s at 3 px). Shorter half-life suppresses faster creep
    // but makes slow aiming cross later or not at all; longer admits
    // more creep. 220 ms keeps 10 px/s creep at ~60% of a 5 px
    // threshold while 25 px/s aiming crosses in ~0.3 s.
    static constexpr uint32_t kDefaultHalfLifeMs = 220;
    static constexpr uint32_t kDefaultClickSuppressMs = 60;

    void configure(bool enabled, int thresholdPx,
                   uint32_t halfLifeMs = kDefaultHalfLifeMs,
                   uint32_t clickSuppressMs = kDefaultClickSuppressMs)
    {
        m_Enabled = enabled;
        m_ThresholdPx = thresholdPx < 1 ? 1 : thresholdPx;
        m_HalfLifeMs = halfLifeMs < 1 ? 1 : halfLifeMs;
        m_ClickSuppressMs = clickSuppressMs;
        reset();
    }

    bool enabled() const { return m_Enabled; }

    RelativeResult addRelative(int dx, int dy, uint32_t nowMs)
    {
        if (!m_Enabled) {
            return { true, dx, dy };
        }

        GateResult gate = updateGate(dx, dy, nowMs);
        if (gate == GateResult::Pass) {
            return { true, dx, dy };
        }
        if (gate == GateResult::Trigger) {
            // Send the accumulated (decayed) motion. The accumulator
            // itself is a velocity estimate and is NOT drained by
            // sending (updateGate caps it at the threshold), or the
            // moving state would exit on the very next event. The
            // decayed portion of a slow start (~3 px at 25 px/s, 5 px
            // strength) is the one-time cost of the rate gate;
            // everything after the trigger passes 1:1.
            RelativeResult result;
            result.dx = static_cast<int>(std::lround(m_TriggerX));
            result.dy = static_cast<int>(std::lround(m_TriggerY));
            result.send = (result.dx != 0 || result.dy != 0);
            return result;
        }
        return {};
    }

    // No timeout flush exists anymore: held motion is never sent just
    // because time passed. Kept for caller compatibility; decay and
    // moving-state exit are evaluated lazily on the next motion event.
    RelativeResult pollRelative(uint32_t)
    {
        return {};
    }

    AbsoluteResult addAbsolute(int x, int y, int width, int height, uint32_t nowMs)
    {
        if (!m_Enabled) {
            m_LastSentValid = true;
            m_LastSentX = x;
            m_LastSentY = y;
            m_LastSentWidth = width;
            m_LastSentHeight = height;
            m_PrevPosValid = true;
            m_PrevX = x;
            m_PrevY = y;
            return { true, x, y, width, height };
        }

        if (!m_LastSentValid || width != m_LastSentWidth || height != m_LastSentHeight) {
            // First position or stream/window size change: resync
            // immediately and restart the gate from here.
            m_AccumX = 0;
            m_AccumY = 0;
            m_Moving = false;
            m_PrevPosValid = true;
            m_PrevX = x;
            m_PrevY = y;
            m_LastGateMs = nowMs;
            m_GateClockValid = true;
            return sendAbsolute(x, y, width, height);
        }

        int dx = m_PrevPosValid ? x - m_PrevX : 0;
        int dy = m_PrevPosValid ? y - m_PrevY : 0;
        m_PrevPosValid = true;
        m_PrevX = x;
        m_PrevY = y;

        GateResult gate = updateGate(dx, dy, nowMs);
        if (gate != GateResult::Hold) {
            // Trigger or moving: send the exact current position.
            return sendAbsolute(x, y, width, height);
        }
        // Holding: absorb the offset. The anchor (last sent position)
        // does not move, so creep cannot step it over a long hold.
        return {};
    }

    // See pollRelative: nothing flushes on a timer.
    AbsoluteResult pollAbsolute(uint32_t)
    {
        return {};
    }

    // A button press (or release) must land at the last sent cursor
    // position: drop held motion instead of flushing it first, and
    // leave the moving state so post-click creep is gated again.
    void noteButtonDown(uint32_t nowMs)
    {
        discardPending();
        if (m_Enabled) {
            m_ClickSuppressValid = true;
            m_ClickSuppressSinceMs = nowMs;
        }
    }

    void discardPending()
    {
        m_AccumX = 0;
        m_AccumY = 0;
        m_PathLength = 0;
        m_Moving = false;
    }

    // Capture loss, ungrab, mode switch, stream end: no stale motion
    // may leak into a later capture, and the next absolute position
    // must send immediately to resynchronize.
    void reset()
    {
        discardPending();
        m_LastSentValid = false;
        m_PrevPosValid = false;
        m_GateClockValid = false;
        m_ClickSuppressValid = false;
    }

    // Nothing is ever pending a timed flush, so the caller never needs
    // to arm a timer for this filter.
    bool hasPending() const
    {
        return false;
    }

    int msUntilFlush(uint32_t) const
    {
        return -1;
    }

private:
    enum class GateResult {
        Hold,    // sub-threshold / suppressed: send nothing
        Trigger, // accumulator crossed threshold: send accumulated/exact
        Pass,    // already moving: send this delta/position as-is
    };

    static uint32_t elapsed(uint32_t nowMs, uint32_t sinceMs)
    {
        // Signed difference: correct across uint32 tick wraparound for
        // intervals well under 2^31 ms.
        int32_t diff = static_cast<int32_t>(nowMs - sinceMs);
        return diff < 0 ? 0 : static_cast<uint32_t>(diff);
    }

    double accumMagnitude() const
    {
        return std::sqrt(m_AccumX * m_AccumX + m_AccumY * m_AccumY);
    }

    bool inClickSuppressWindow(uint32_t nowMs) const
    {
        return m_ClickSuppressValid &&
               elapsed(nowMs, m_ClickSuppressSinceMs) < m_ClickSuppressMs;
    }

    // Feed one delta into the leaky accumulator and decide whether it
    // may be sent. Decay is applied for the time since the previous
    // delta before this one is added.
    GateResult updateGate(int dx, int dy, uint32_t nowMs)
    {
        if (m_GateClockValid) {
            uint32_t dtMs = elapsed(nowMs, m_LastGateMs);
            if (dtMs > 0) {
                double decay = std::pow(0.5,
                    static_cast<double>(dtMs) / m_HalfLifeMs);
                m_AccumX *= decay;
                m_AccumY *= decay;
                m_PathLength *= decay;
            }
        }
        m_GateClockValid = true;
        m_LastGateMs = nowMs;

        if (m_Moving && accumMagnitude() < 0.5 * m_ThresholdPx) {
            // Rate fell below the exit threshold (half the entry
            // rate): back to holding. Checked after decay, before
            // adding this delta, so the first creep event after a
            // long still hold is already gated.
            m_Moving = false;
            m_AccumX = 0;
            m_AccumY = 0;
            m_PathLength = 0;
        }

        if (!m_Moving && inClickSuppressWindow(nowMs)) {
            // Contact-patch hop right after a press: drop sub-threshold
            // motion instead of accumulating it, so it cannot trigger
            // the start of a drag. A delta that alone reaches the
            // threshold is deliberate and still triggers below.
            if (std::sqrt(static_cast<double>(dx) * dx +
                          static_cast<double>(dy) * dy) < m_ThresholdPx) {
                m_AccumX = 0;
                m_AccumY = 0;
                m_PathLength = 0;
                return GateResult::Hold;
            }
        }

        m_AccumX += dx;
        m_AccumY += dy;
        m_PathLength += std::sqrt(static_cast<double>(dx) * dx +
                                  static_cast<double>(dy) * dy);

        if (m_Moving) {
            // Cap the accumulator at the entry threshold so a fast
            // flick does not keep the gate open for over a second
            // after stopping: exit then takes one half-life of decay.
            double mag = accumMagnitude();
            if (mag > m_ThresholdPx) {
                double scale = m_ThresholdPx / mag;
                m_AccumX *= scale;
                m_AccumY *= scale;
            }
            return GateResult::Pass;
        }
        // Direction consistency: net accumulator vs decayed path
        // length. Deliberate motion is mostly one direction (ratio
        // near 1); white centroid noise has a large path length but
        // little net (ratio ~0.2-0.3), so a noise burst that pushes
        // the accumulator over the threshold does not open the gate.
        if (accumMagnitude() >= m_ThresholdPx &&
                accumMagnitude() >= 0.5 * m_PathLength) {
            m_Moving = true;
            m_TriggerX = m_AccumX;
            m_TriggerY = m_AccumY;
            // Cap at the threshold: enough velocity state to stay in
            // the moving state while motion continues, one half-life
            // of decay to exit once it stops.
            double scale = m_ThresholdPx / accumMagnitude();
            m_AccumX *= scale;
            m_AccumY *= scale;
            return GateResult::Trigger;
        }
        return GateResult::Hold;
    }

    AbsoluteResult sendAbsolute(int x, int y, int width, int height)
    {
        m_LastSentValid = true;
        m_LastSentX = x;
        m_LastSentY = y;
        m_LastSentWidth = width;
        m_LastSentHeight = height;
        return { true, x, y, width, height };
    }

    bool m_Enabled = false;
    int m_ThresholdPx = 4;
    uint32_t m_HalfLifeMs = kDefaultHalfLifeMs;
    uint32_t m_ClickSuppressMs = kDefaultClickSuppressMs;

    // Leaky accumulator and gate state, shared by both mouse modes
    // (only one mode is active at a time; reset() runs on mode switch
    // via capture loss).
    double m_AccumX = 0;
    double m_AccumY = 0;
    double m_PathLength = 0;
    double m_TriggerX = 0;
    double m_TriggerY = 0;
    bool m_Moving = false;
    bool m_GateClockValid = false;
    uint32_t m_LastGateMs = 0;

    bool m_LastSentValid = false;
    int m_LastSentX = 0;
    int m_LastSentY = 0;
    int m_LastSentWidth = 0;
    int m_LastSentHeight = 0;

    bool m_PrevPosValid = false;
    int m_PrevX = 0;
    int m_PrevY = 0;

    bool m_ClickSuppressValid = false;
    uint32_t m_ClickSuppressSinceMs = 0;
};
