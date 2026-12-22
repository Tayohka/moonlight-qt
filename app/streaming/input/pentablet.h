// SPDX-License-Identifier: GPL-3.0-or-later
// Pen tablet forwarding for Linux clients.
//
// SDL2 has no pen API: a graphics tablet (Wacom Intuos and friends) reaches
// Moonlight as mouse motion plus clicks, so pressure, hover and the barrel
// buttons are lost before anything is sent to the host. This reader bypasses
// SDL, reads the tablet directly from evdev, and sends native pen events
// (LiSendPenEvent) to hosts that advertise LI_FF_PEN_TOUCH_EVENTS, the same
// events the Android clients send for an S Pen.
//
// While the stream has input capture, the tablet is grabbed exclusively
// (EVIOCGRAB) so the local compositor never sees the pen: KWin maps a tablet
// absolutely onto the local screen, which otherwise warps the local cursor
// onto whatever local UI sits under the pen position (e.g. an on-screen
// keyboard) and steals it from the stream. Only the pen device is grabbed;
// the touchscreen and every other input device are untouched. Which device
// counts as the pen is decided by PenTabletSelection scoring below, not by
// event-node order: touchscreen controllers can expose pen-like nodes.
//
// On non-Linux platforms this is a no-op stub.
#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

struct PenTabletConfig {
    bool enabled = true;
    bool grabWhileStreaming = true;
    bool fitMapping = true; // true: crop tablet area to stream aspect; false: stretch
    bool rotate180 = false;
    bool swapBarrelButtons = false;
    bool sendHover = true;
    int pressurePercent = 100; // 50..200
    int streamWidth = 0;
    int streamHeight = 0;
};

// Pure mapping/pressure math, kept free of Qt/SDL/evdev so it can be unit
// tested standalone.
namespace PenTabletMath {

struct AxisRange {
    double minimum = 0.0;
    double maximum = 0.0;
    double resolution = 0.0; // units per mm, 0 when the device doesn't report it
};

inline double clamp01(double v)
{
    return std::min(1.0, std::max(0.0, v));
}

inline double normalizeAxis(double value, const AxisRange& range)
{
    if (range.maximum <= range.minimum) {
        return 0.0;
    }
    return clamp01((value - range.minimum) / (range.maximum - range.minimum));
}

// Physical aspect ratio (width / height) of the tablet's active area. Uses
// axis resolution (units per mm) when both axes report it, which gives the
// true physical shape even when X and Y have different unit scales; falls
// back to the raw axis-range ratio.
inline double tabletAspect(const AxisRange& x, const AxisRange& y)
{
    double xSpan = x.maximum - x.minimum;
    double ySpan = y.maximum - y.minimum;
    if (xSpan <= 0.0 || ySpan <= 0.0) {
        return 1.0;
    }
    if (x.resolution > 0.0 && y.resolution > 0.0) {
        return (xSpan / x.resolution) / (ySpan / y.resolution);
    }
    return xSpan / ySpan;
}

// Map a normalized tablet position (0..1 on both axes) to a normalized
// stream position. In fit mode the tablet area is cropped, centered, to the
// stream's aspect ratio so circles stay circles; positions in the cropped
// margin clamp to the stream edge. In stretch mode the full tablet maps to
// the full stream. rotate180 flips both axes (left-handed use).
inline void mapPoint(double nx, double ny, double tabletAspectRatio, double streamAspectRatio,
                     bool fit, bool rotate180, double& outX, double& outY)
{
    double x = nx;
    double y = ny;
    if (fit && tabletAspectRatio > 0.0 && streamAspectRatio > 0.0) {
        if (tabletAspectRatio > streamAspectRatio) {
            // Tablet is wider than the stream: crop left/right.
            double usable = streamAspectRatio / tabletAspectRatio;
            x = (nx - (1.0 - usable) / 2.0) / usable;
        }
        else if (tabletAspectRatio < streamAspectRatio) {
            // Tablet is taller than the stream: crop top/bottom.
            double usable = tabletAspectRatio / streamAspectRatio;
            y = (ny - (1.0 - usable) / 2.0) / usable;
        }
    }
    x = clamp01(x);
    y = clamp01(y);
    if (rotate180) {
        x = 1.0 - x;
        y = 1.0 - y;
    }
    outX = x;
    outY = y;
}

// Scale normalized pressure by the sensitivity setting. A tip that is down
// always reports a small nonzero pressure, so a light tap whose raw pressure
// reads 0 still registers as contact on the host.
inline double scalePressure(double normalizedPressure, int pressurePercent, bool tipDown)
{
    double scaled = clamp01(normalizedPressure * (pressurePercent / 100.0));
    if (tipDown && scaled < 0.005) {
        scaled = 0.005;
    }
    return scaled;
}

// Tilt magnitude in degrees from vertical, matching the Android client's
// AXIS_TILT semantics. evdev ABS_TILT_X/Y are degrees on Wacom/Huion-class
// hardware; a range far beyond +/-90 means centidegrees, so rescale those.
inline int tiltDegrees(double tiltX, double tiltY, double tiltRangeMax)
{
    double scale = std::abs(tiltRangeMax) > 180.0 ? 0.01 : 1.0;
    double magnitude = std::sqrt(tiltX * tiltX + tiltY * tiltY) * scale;
    return (int)std::min(90.0, std::max(0.0, std::round(magnitude)));
}

} // namespace PenTabletMath

// Pure device-selection scoring, kept free of evdev so it can be unit
// tested standalone.
//
// Why scoring at all: the basic capability probe (ABS_X/Y/PRESSURE +
// BTN_TOOL_PEN, no ABS_MT_SLOT) is NOT unique to graphics tablets. The
// Steam Deck's FocalTech touchscreen controller exposes a node
// ("FTS3528:00 2808:1015 UNKNOWN") that passes it, and first-match-by-
// event-number selection grabbed that node and ignored the real Wacom
// (observed on-device Dec 22, 2026). Grabbing a touchscreen node is
// doubly bad: pen forwarding gets finger noise, and local finger input
// (on-screen keyboard) is stolen from the compositor.
//
// So candidates are scored on how tablet-like they are, the best score
// wins (ties break toward the lower event number, i.e. scan order), and
// a candidate below kAcceptThreshold is never grabbed at all: the
// reader keeps rescanning instead, because a real tablet may connect
// later (Bluetooth tablets routinely wake mid-stream). Leaving a weak
// candidate with the compositor is the safe failure mode.
namespace PenTabletSelection {

struct Candidate {
    std::string name;
    uint16_t vendorId = 0;
    bool hasStylusButton = false;       // BTN_STYLUS
    bool hasSecondStylusButton = false; // BTN_STYLUS2
    bool hasDistance = false;           // ABS_DISTANCE (hover height)
    bool hasTilt = false;               // ABS_TILT_X/Y
    bool propDirect = false;            // INPUT_PROP_DIRECT
    double pressureMaximum = 0.0;
};

struct Assessment {
    int score = 0;
    bool acceptable = false;
};

// A lone name hint ("pen" alone, +30) or pressure range alone is not
// enough; a known tablet vendor (+60), or a name hint plus any real
// pen hardware signal (stylus button/distance), clears this easily.
inline constexpr int kAcceptThreshold = 40;

inline std::string lowercased(const std::string& s)
{
    std::string out = s;
    for (char& c : out) {
        c = (char)std::tolower((unsigned char)c);
    }
    return out;
}

inline bool contains(const std::string& haystack, const char* needle)
{
    return haystack.find(needle) != std::string::npos;
}

inline Assessment assess(const Candidate& c)
{
    int score = 0;
    const std::string name = lowercased(c.name);

    // Vendor identity: the strongest single signal.
    if (c.vendorId == 0x056a) {        // Wacom
        score += 60;
    }
    else if (c.vendorId == 0x256c ||   // Huion / Gaomon
             c.vendorId == 0x28bd) {   // XP-Pen
        score += 50;
    }

    // Name hints. A real tablet's pen node almost always says so
    // ("Wacom Intuos BT S Pen"); touchscreen controllers say things
    // like "FTS3528:00 2808:1015 UNKNOWN" instead.
    if (contains(name, "wacom")) score += 40;
    if (contains(name, "huion") || contains(name, "xp-pen") ||
        contains(name, "gaomon") || contains(name, "ugee") ||
        contains(name, "veikk")) score += 30;
    if (contains(name, "pen")) score += 30;
    if (contains(name, "stylus")) score += 25;
    if (contains(name, "tablet")) score += 25;
    if (contains(name, "digitizer")) score += 20;

    // Pen hardware signals a finger touchscreen node does not have.
    if (c.hasStylusButton) score += 25;
    if (c.hasSecondStylusButton) score += 10;
    if (c.hasDistance) score += 20;
    if (c.hasTilt) score += 10;

    // Graphics tablets report thousands of pressure levels; touch
    // controllers that fake a pressure axis usually report <= 255.
    if (c.pressureMaximum >= 4096.0) score += 15;
    else if (c.pressureMaximum >= 1024.0) score += 10;
    else if (c.pressureMaximum >= 256.0) score += 5;

    // Touchscreen-controller tells.
    if (contains(name, "unknown")) score -= 60;
    if (contains(name, "touchscreen") || contains(name, "touch screen")) score -= 50;
    if (contains(name, "focaltech") || contains(name, "fts")) score -= 40;

    // INPUT_PROP_DIRECT (0x01, "direct input devices") is set on BOTH
    // touchscreens and real pen nodes (the Wacom Intuos BT S Pen
    // reports PROP=1), so it must never exclude a device by itself.
    // Only the combination direct + no stylus buttons reads as a
    // finger touchscreen rather than a pen.
    if (c.propDirect && !c.hasStylusButton && !c.hasSecondStylusButton) {
        score -= 30;
    }

    Assessment result;
    result.score = score;
    result.acceptable = score >= kAcceptThreshold;
    return result;
}

} // namespace PenTabletSelection

class PenTabletForwarder {
public:
    explicit PenTabletForwarder(const PenTabletConfig& config);
    ~PenTabletForwarder();

    PenTabletForwarder(const PenTabletForwarder&) = delete;
    PenTabletForwarder& operator=(const PenTabletForwarder&) = delete;

    // Called from the SDL/main thread when stream input capture and window
    // focus change. Activating starts the reader (once) and grabs the
    // tablet; deactivating ends any stroke on the host, releases the grab
    // and closes the device so the pen works locally again. No-ops when
    // disabled in settings. While the host does not advertise pen support
    // the tablet is never opened or grabbed (old mouse behavior is kept),
    // but the reader keeps rechecking the host flags so forwarding can
    // start if they appear after the first capture.
    void setActive(bool active);

    // Stop the reader thread, ending any stroke first. Idempotent. Must run
    // before LiStopConnection() so the final pen-up can still be sent.
    void shutdown();

private:
    struct Impl;
    std::unique_ptr<Impl> m_Impl;
};
