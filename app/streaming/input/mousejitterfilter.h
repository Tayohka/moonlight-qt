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
// This filter holds sub-threshold motion instead of sending it:
//  - Relative mode: deltas accumulate (oscillation cancels itself out).
//    The accumulated total is sent as soon as its magnitude reaches the
//    threshold, or after a timeout so slow deliberate movement is delayed
//    by at most the timeout rather than eaten.
//  - Absolute mode: positions within the threshold radius of the last
//    sent position are held. A position is sent when it leaves the
//    radius, or once it has been stable for the timeout (resting jitter
//    keeps changing, so it never flushes; a deliberate 1 px nudge that
//    then stops does).
//  - Click stabilization: a button press discards any held motion, so
//    the click lands at the last sent cursor position. For a brief
//    window after the press, sub-threshold motion (the contact-patch
//    hop) is discarded rather than held; motion that reaches the
//    threshold still sends immediately, so drags are unaffected beyond
//    losing at most a sub-threshold amount in that window.
//
// Above-threshold motion is always sent in the same event it arrives in,
// with the full accumulated total: no added latency and no lost motion
// for deliberate movement. Disabled, everything passes through exactly
// as before.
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

    static constexpr uint32_t kDefaultTimeoutMs = 120;
    static constexpr uint32_t kDefaultClickSuppressMs = 60;

    void configure(bool enabled, int thresholdPx,
                   uint32_t timeoutMs = kDefaultTimeoutMs,
                   uint32_t clickSuppressMs = kDefaultClickSuppressMs)
    {
        m_Enabled = enabled;
        m_ThresholdPx = thresholdPx < 1 ? 1 : thresholdPx;
        m_TimeoutMs = timeoutMs;
        m_ClickSuppressMs = clickSuppressMs;
        reset();
    }

    bool enabled() const { return m_Enabled; }

    RelativeResult addRelative(int dx, int dy, uint32_t nowMs)
    {
        if (!m_Enabled) {
            return { true, dx, dy };
        }

        if (!m_RelPending) {
            m_RelPending = true;
            m_RelSinceMs = nowMs;
            m_RelDx = 0;
            m_RelDy = 0;
        }
        m_RelDx += dx;
        m_RelDy += dy;

        if (magnitude(m_RelDx, m_RelDy) >= m_ThresholdPx) {
            return takeRelative();
        }
        if (inClickSuppressWindow(nowMs)) {
            // Contact-patch hop right after a press: drop it instead of
            // holding it, so it cannot flush into the start of a drag.
            clearRelative();
            return {};
        }
        if (elapsed(nowMs, m_RelSinceMs) >= m_TimeoutMs) {
            return takeRelative();
        }
        return {};
    }

    // Flush held relative motion whose timeout has expired. Sends
    // nothing if the accumulated net motion cancelled itself out.
    RelativeResult pollRelative(uint32_t nowMs)
    {
        if (!m_Enabled || !m_RelPending ||
                elapsed(nowMs, m_RelSinceMs) < m_TimeoutMs) {
            return {};
        }
        return takeRelative();
    }

    AbsoluteResult addAbsolute(int x, int y, int width, int height, uint32_t nowMs)
    {
        if (!m_Enabled) {
            m_LastSentValid = true;
            m_LastSentX = x;
            m_LastSentY = y;
            m_LastSentWidth = width;
            m_LastSentHeight = height;
            clearAbsolutePending();
            return { true, x, y, width, height };
        }

        // A held position that has been stable past the timeout flushes
        // before this newer position is considered, so a deliberate
        // nudge is never overwritten by later jitter.
        AbsoluteResult flushed = pollAbsolute(nowMs);

        if (!m_LastSentValid || width != m_LastSentWidth || height != m_LastSentHeight) {
            clearAbsolutePending();
            return sendAbsolute(x, y, width, height);
        }

        if (magnitude(x - m_LastSentX, y - m_LastSentY) >= m_ThresholdPx) {
            clearAbsolutePending();
            return sendAbsolute(x, y, width, height);
        }

        if (inClickSuppressWindow(nowMs)) {
            clearAbsolutePending();
            return flushed;
        }

        if (x == m_LastSentX && y == m_LastSentY) {
            // Back at the sent position: nothing held anymore.
            clearAbsolutePending();
            return flushed;
        }

        if (!m_AbsPending || x != m_AbsPendingX || y != m_AbsPendingY ||
                width != m_AbsPendingWidth || height != m_AbsPendingHeight) {
            m_AbsPending = true;
            m_AbsPendingX = x;
            m_AbsPendingY = y;
            m_AbsPendingWidth = width;
            m_AbsPendingHeight = height;
            m_AbsPendingSinceMs = nowMs;
        }
        return flushed;
    }

    // Flush a held absolute position once it has been stable for the
    // timeout. Continuously changing jitter keeps resetting the
    // stability clock and never flushes.
    AbsoluteResult pollAbsolute(uint32_t nowMs)
    {
        if (!m_Enabled || !m_AbsPending ||
                elapsed(nowMs, m_AbsPendingSinceMs) < m_TimeoutMs) {
            return {};
        }
        int x = m_AbsPendingX, y = m_AbsPendingY;
        int width = m_AbsPendingWidth, height = m_AbsPendingHeight;
        clearAbsolutePending();
        if (m_LastSentValid && x == m_LastSentX && y == m_LastSentY &&
                width == m_LastSentWidth && height == m_LastSentHeight) {
            return {};
        }
        return sendAbsolute(x, y, width, height);
    }

    // A button press (or release) must land at the last sent cursor
    // position: drop held motion instead of flushing it first.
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
        clearRelative();
        clearAbsolutePending();
    }

    // Capture loss, ungrab, mode switch, stream end: no stale delta or
    // position may flush into a later capture, and the next absolute
    // position must send immediately to resynchronize.
    void reset()
    {
        discardPending();
        m_LastSentValid = false;
        m_ClickSuppressValid = false;
    }

    bool hasPending() const
    {
        return m_Enabled && (m_RelPending || m_AbsPending);
    }

    // Milliseconds until the next timeout flush is due, or -1 if
    // nothing is held. Lets the caller arm a one-shot timer instead of
    // polling.
    int msUntilFlush(uint32_t nowMs) const
    {
        if (!hasPending()) {
            return -1;
        }
        int best = -1;
        if (m_RelPending) {
            best = remaining(nowMs, m_RelSinceMs);
        }
        if (m_AbsPending) {
            int absRemaining = remaining(nowMs, m_AbsPendingSinceMs);
            if (best < 0 || absRemaining < best) {
                best = absRemaining;
            }
        }
        return best;
    }

private:
    static double magnitude(int dx, int dy)
    {
        return std::sqrt(static_cast<double>(dx) * dx +
                         static_cast<double>(dy) * dy);
    }

    static uint32_t elapsed(uint32_t nowMs, uint32_t sinceMs)
    {
        // Signed difference: correct across uint32 tick wraparound for
        // intervals well under 2^31 ms.
        int32_t diff = static_cast<int32_t>(nowMs - sinceMs);
        return diff < 0 ? 0 : static_cast<uint32_t>(diff);
    }

    int remaining(uint32_t nowMs, uint32_t sinceMs) const
    {
        uint32_t e = elapsed(nowMs, sinceMs);
        return e >= m_TimeoutMs ? 0 : static_cast<int>(m_TimeoutMs - e);
    }

    bool inClickSuppressWindow(uint32_t nowMs) const
    {
        return m_ClickSuppressValid &&
               elapsed(nowMs, m_ClickSuppressSinceMs) < m_ClickSuppressMs;
    }

    RelativeResult takeRelative()
    {
        RelativeResult result;
        result.dx = m_RelDx;
        result.dy = m_RelDy;
        result.send = (result.dx != 0 || result.dy != 0);
        clearRelative();
        return result;
    }

    void clearRelative()
    {
        m_RelPending = false;
        m_RelDx = 0;
        m_RelDy = 0;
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

    void clearAbsolutePending()
    {
        m_AbsPending = false;
    }

    bool m_Enabled = false;
    int m_ThresholdPx = 3;
    uint32_t m_TimeoutMs = kDefaultTimeoutMs;
    uint32_t m_ClickSuppressMs = kDefaultClickSuppressMs;

    bool m_RelPending = false;
    int m_RelDx = 0;
    int m_RelDy = 0;
    uint32_t m_RelSinceMs = 0;

    bool m_LastSentValid = false;
    int m_LastSentX = 0;
    int m_LastSentY = 0;
    int m_LastSentWidth = 0;
    int m_LastSentHeight = 0;

    bool m_AbsPending = false;
    int m_AbsPendingX = 0;
    int m_AbsPendingY = 0;
    int m_AbsPendingWidth = 0;
    int m_AbsPendingHeight = 0;
    uint32_t m_AbsPendingSinceMs = 0;

    bool m_ClickSuppressValid = false;
    uint32_t m_ClickSuppressSinceMs = 0;
};
