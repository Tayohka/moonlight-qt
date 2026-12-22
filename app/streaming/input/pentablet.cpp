// SPDX-License-Identifier: GPL-3.0-or-later
#include "pentablet.h"

#if defined(__linux__)

#include <Limelight.h>
#include "SDL_compat.h"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include <dirent.h>
#include <fcntl.h>
#include <linux/input.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace {

bool testBit(const unsigned long* bits, int bit)
{
    return (bits[bit / (8 * sizeof(unsigned long))] >> (bit % (8 * sizeof(unsigned long)))) & 1UL;
}

struct DeviceInfo {
    std::string path;
    std::string name;
    uint16_t vendorId = 0;
    uint16_t productId = 0;
    int score = 0;
    bool acceptable = false;
    PenTabletMath::AxisRange xAxis;
    PenTabletMath::AxisRange yAxis;
    PenTabletMath::AxisRange pressureAxis;
    PenTabletMath::AxisRange distanceAxis;
    bool hasDistance = false;
    bool hasTilt = false;
    double tiltRangeMax = 0.0;
};

struct PenState {
    int rawX = 0;
    int rawY = 0;
    int rawPressure = 0;
    int rawDistance = 0;
    int tiltX = 0;
    int tiltY = 0;
    bool toolPen = false;
    bool toolRubber = false;
    bool tipDown = false;
    bool barrelPrimary = false;   // BTN_STYLUS
    bool barrelSecondary = false; // BTN_STYLUS2

    bool inProximity() const { return toolPen || toolRubber; }
};

bool readAxis(int fd, int code, PenTabletMath::AxisRange& range)
{
    input_absinfo info = {};
    if (ioctl(fd, EVIOCGABS(code), &info) < 0) {
        return false;
    }
    range.minimum = info.minimum;
    range.maximum = info.maximum;
    range.resolution = info.resolution;
    return range.maximum > range.minimum;
}

// Basic capability gate: absolute X/Y/pressure axes and a pen tool, no
// multitouch slot. That excludes touchpads and multitouch nodes, which
// must stay with the compositor so finger input on local UI keeps working
// while the pen is grabbed. It does NOT uniquely identify a graphics
// tablet, though: the Steam Deck's FocalTech touchscreen controller
// exposes a node that passes this gate. Passing only makes a device a
// candidate; PenTabletSelection scoring decides whether it is actually
// a tablet worth grabbing.
bool probeDevice(int fd, DeviceInfo& info)
{
    unsigned long evBits[(EV_MAX + 8 * sizeof(unsigned long)) / (8 * sizeof(unsigned long))] = {};
    if (ioctl(fd, EVIOCGBIT(0, sizeof(evBits)), evBits) < 0 ||
        !testBit(evBits, EV_ABS) || !testBit(evBits, EV_KEY)) {
        return false;
    }

    unsigned long absBits[(ABS_MAX + 8 * sizeof(unsigned long)) / (8 * sizeof(unsigned long))] = {};
    unsigned long keyBits[(KEY_MAX + 8 * sizeof(unsigned long)) / (8 * sizeof(unsigned long))] = {};
    if (ioctl(fd, EVIOCGBIT(EV_ABS, sizeof(absBits)), absBits) < 0 ||
        ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(keyBits)), keyBits) < 0) {
        return false;
    }

    if (!testBit(absBits, ABS_X) || !testBit(absBits, ABS_Y) ||
        !testBit(absBits, ABS_PRESSURE) || testBit(absBits, ABS_MT_SLOT) ||
        !testBit(keyBits, BTN_TOOL_PEN)) {
        return false;
    }

    if (!readAxis(fd, ABS_X, info.xAxis) || !readAxis(fd, ABS_Y, info.yAxis) ||
        !readAxis(fd, ABS_PRESSURE, info.pressureAxis)) {
        return false;
    }

    info.hasDistance = testBit(absBits, ABS_DISTANCE) &&
                       readAxis(fd, ABS_DISTANCE, info.distanceAxis);
    if (testBit(absBits, ABS_TILT_X) && testBit(absBits, ABS_TILT_Y)) {
        PenTabletMath::AxisRange tiltAxis;
        if (readAxis(fd, ABS_TILT_X, tiltAxis)) {
            info.hasTilt = true;
            info.tiltRangeMax = std::max(std::abs(tiltAxis.minimum), std::abs(tiltAxis.maximum));
        }
    }

    char name[256] = {};
    if (ioctl(fd, EVIOCGNAME(sizeof(name)), name) >= 0) {
        info.name = name;
    }

    input_id id = {};
    if (ioctl(fd, EVIOCGID, &id) >= 0) {
        info.vendorId = id.vendor;
        info.productId = id.product;
    }

    unsigned long propBits[(INPUT_PROP_MAX + 8 * sizeof(unsigned long)) /
                           (8 * sizeof(unsigned long))] = {};
    bool propDirect = ioctl(fd, EVIOCGPROP(sizeof(propBits)), propBits) >= 0 &&
                      testBit(propBits, INPUT_PROP_DIRECT);

    PenTabletSelection::Candidate candidate;
    candidate.name = info.name;
    candidate.vendorId = info.vendorId;
    candidate.hasStylusButton = testBit(keyBits, BTN_STYLUS);
    candidate.hasSecondStylusButton = testBit(keyBits, BTN_STYLUS2);
    candidate.hasDistance = info.hasDistance;
    candidate.hasTilt = info.hasTilt;
    candidate.propDirect = propDirect;
    candidate.pressureMaximum = info.pressureAxis.maximum;
    PenTabletSelection::Assessment assessment = PenTabletSelection::assess(candidate);
    info.score = assessment.score;
    info.acceptable = assessment.acceptable;
    return true;
}

void syncStateFromDevice(int fd, PenState& state)
{
    input_absinfo info = {};
    if (ioctl(fd, EVIOCGABS(ABS_X), &info) >= 0) state.rawX = info.value;
    if (ioctl(fd, EVIOCGABS(ABS_Y), &info) >= 0) state.rawY = info.value;
    if (ioctl(fd, EVIOCGABS(ABS_PRESSURE), &info) >= 0) state.rawPressure = info.value;
    if (ioctl(fd, EVIOCGABS(ABS_DISTANCE), &info) >= 0) state.rawDistance = info.value;
    if (ioctl(fd, EVIOCGABS(ABS_TILT_X), &info) >= 0) state.tiltX = info.value;
    if (ioctl(fd, EVIOCGABS(ABS_TILT_Y), &info) >= 0) state.tiltY = info.value;

    unsigned long keyBits[(KEY_MAX + 8 * sizeof(unsigned long)) / (8 * sizeof(unsigned long))] = {};
    if (ioctl(fd, EVIOCGKEY(sizeof(keyBits)), keyBits) >= 0) {
        state.toolPen = testBit(keyBits, BTN_TOOL_PEN);
        state.toolRubber = testBit(keyBits, BTN_TOOL_RUBBER);
        state.tipDown = testBit(keyBits, BTN_TOUCH);
        state.barrelPrimary = testBit(keyBits, BTN_STYLUS);
        state.barrelSecondary = testBit(keyBits, BTN_STYLUS2);
    }
}

} // namespace

struct PenTabletForwarder::Impl {
    explicit Impl(const PenTabletConfig& cfg) : config(cfg)
    {
        if (pipe2(wakePipe, O_NONBLOCK | O_CLOEXEC) < 0) {
            wakePipe[0] = wakePipe[1] = -1;
        }
    }

    ~Impl()
    {
        shutdown();
        if (wakePipe[0] >= 0) close(wakePipe[0]);
        if (wakePipe[1] >= 0) close(wakePipe[1]);
    }

    void wake()
    {
        if (wakePipe[1] >= 0) {
            char byte = 1;
            ssize_t ignored = write(wakePipe[1], &byte, 1);
            (void)ignored;
        }
    }

    void setActive(bool active)
    {
        if (!config.enabled) {
            if (active && !disabledLogged) {
                disabledLogged = true;
                SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                            "Pen tablet: forwarding disabled in settings, "
                            "leaving the tablet as a mouse");
            }
            return;
        }
        if (active && !threadStarted) {
            // Start the reader thread even if the host has not advertised
            // pen support yet: feature flags can land after the first
            // capture, and the reader rechecks them periodically (see
            // run()). The tablet is only ever opened/grabbed while the
            // host advertises LI_FF_PEN_TOUCH_EVENTS, so an unsupported
            // host still keeps the old mouse behavior.
            threadStarted = true;
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "Pen tablet: reader starting (host feature flags 0x%x)",
                        (unsigned)LiGetHostFeatureFlags());
            thread = std::thread(&Impl::run, this);
        }
        bool wasActive = desiredActive.exchange(active);
        if (wasActive != active) {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "Pen tablet: %s", active ? "activated" : "deactivated");
        }
        wake();
    }

    void shutdown()
    {
        if (threadStarted && !stopRequested.exchange(true)) {
            desiredActive.store(false);
            wake();
            if (thread.joinable()) {
                thread.join();
            }
        }
    }

    // ----- reader thread -----

    void run()
    {
        while (!stopRequested.load()) {
            if (desiredActive.load()) {
                // Rechecked every pass, not just at first activation:
                // host feature flags may only appear after the first
                // capture, and forwarding should then begin without the
                // user toggling capture. While unsupported the tablet
                // is never opened or grabbed.
                unsigned flags = (unsigned)LiGetHostFeatureFlags();
                bool supported = (flags & LI_FF_PEN_TOUCH_EVENTS) != 0;
                if (supported != hostSupported) {
                    hostSupported = supported;
                    if (supported) {
                        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                                    "Pen tablet: host advertises pen support "
                                    "(feature flags 0x%x)", flags);
                    }
                    else {
                        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                                    "Pen tablet: host does not advertise pen "
                                    "support (feature flags 0x%x), leaving "
                                    "the tablet as a mouse; rechecking", flags);
                        closeDevice(true);
                    }
                }
            }

            if (!desiredActive.load() && fd >= 0) {
                closeDevice(true);
            }

            if (fd < 0) {
                if (desiredActive.load() && hostSupported) {
                    openDevice();
                }
                if (fd < 0) {
                    waitForWake(1000); // rescan periodically for hotplug/reconnect
                    continue;
                }
            }

            pollfd fds[2] = {};
            fds[0].fd = fd;
            fds[0].events = POLLIN;
            fds[1].fd = wakePipe[0];
            fds[1].events = POLLIN;
            int ret = poll(fds, wakePipe[0] >= 0 ? 2 : 1, 1000);
            if (ret < 0) {
                if (errno == EINTR) {
                    continue;
                }
                closeDevice(true);
                continue;
            }

            if (wakePipe[0] >= 0 && (fds[1].revents & POLLIN)) {
                char buffer[64];
                while (read(wakePipe[0], buffer, sizeof(buffer)) > 0) {
                }
                if (!desiredActive.load() || stopRequested.load()) {
                    // Ungrab/focus loss/quit: end the stroke cleanly and hand
                    // the tablet back to the local compositor.
                    closeDevice(true);
                    continue;
                }
            }

            if (fds[0].revents & (POLLHUP | POLLERR)) {
                SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                            "Pen tablet: %s disconnected", device.name.c_str());
                closeDevice(true);
                continue;
            }
            if (fds[0].revents & POLLIN) {
                if (!readEvents()) {
                    SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                                "Pen tablet: %s disconnected", device.name.c_str());
                    closeDevice(true);
                }
            }
        }
        closeDevice(true);
    }

    void waitForWake(int timeoutMs)
    {
        if (wakePipe[0] < 0) {
            poll(nullptr, 0, timeoutMs);
            return;
        }
        pollfd pfd = {};
        pfd.fd = wakePipe[0];
        pfd.events = POLLIN;
        if (poll(&pfd, 1, timeoutMs) > 0 && (pfd.revents & POLLIN)) {
            char buffer[64];
            while (read(wakePipe[0], buffer, sizeof(buffer)) > 0) {
            }
        }
    }

    void openDevice()
    {
        DIR* dir = opendir("/dev/input");
        if (dir == nullptr) {
            if (!scanFailureLogged) {
                scanFailureLogged = true;
                SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                            "Pen tablet: cannot open /dev/input: %s", strerror(errno));
            }
            return;
        }

        std::vector<std::string> nodes;
        while (dirent* entry = readdir(dir)) {
            if (strncmp(entry->d_name, "event", 5) == 0) {
                nodes.push_back(entry->d_name);
            }
        }
        closedir(dir);
        std::sort(nodes.begin(), nodes.end(), [](const std::string& a, const std::string& b) {
            return atoi(a.c_str() + 5) < atoi(b.c_str() + 5);
        });

        // Collect every candidate that passes the capability gate, then
        // pick by score. First-match-by-event-number grabbed the Steam
        // Deck's touchscreen controller node ahead of the real Wacom.
        struct ScannedCandidate {
            int fd;
            DeviceInfo info;
        };
        std::vector<ScannedCandidate> candidates;
        int permissionDenied = 0;
        for (const std::string& node : nodes) {
            std::string path = "/dev/input/" + node;
            int candidate = open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
            if (candidate < 0) {
                if (errno == EACCES || errno == EPERM) {
                    permissionDenied++;
                }
                continue;
            }
            DeviceInfo info;
            info.path = path;
            if (!probeDevice(candidate, info)) {
                close(candidate);
                continue;
            }
            candidates.push_back({candidate, info});
        }

        // Highest score wins; ties keep scan order (lowest event
        // number), so selection is deterministic.
        int chosenIndex = -1;
        for (size_t i = 0; i < candidates.size(); i++) {
            if (!candidates[i].info.acceptable) {
                continue;
            }
            if (chosenIndex < 0 ||
                candidates[i].info.score > candidates[chosenIndex].info.score) {
                chosenIndex = (int)i;
            }
        }

        // Log the full candidate picture whenever it changes, so a wrong
        // or missing selection is diagnosable from the log alone without
        // spamming every 1 s rescan.
        std::string signature;
        for (size_t i = 0; i < candidates.size(); i++) {
            const DeviceInfo& info = candidates[i].info;
            signature += info.path + "|" + info.name + "|" +
                         std::to_string(info.score) + "|" +
                         ((int)i == chosenIndex ? "chosen" :
                          info.acceptable ? "outscored" : "rejected") + ";";
        }
        signature += "denied=" + std::to_string(permissionDenied);
        if (signature != lastScanSignature) {
            lastScanSignature = signature;
            if (candidates.empty()) {
                SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                            "Pen tablet: no pen candidates found "
                            "(%d input devices denied access)%s",
                            permissionDenied,
                            permissionDenied > 0
                                ? "; check /dev/input permissions or Flatpak "
                                  "device access"
                                : "");
            }
            for (size_t i = 0; i < candidates.size(); i++) {
                const DeviceInfo& info = candidates[i].info;
                SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                            "Pen tablet: candidate %s (%s) vendor %04x "
                            "product %04x score %d: %s",
                            info.name.c_str(), info.path.c_str(),
                            info.vendorId, info.productId, info.score,
                            (int)i == chosenIndex ? "chosen" :
                            info.acceptable ? "acceptable but outscored" :
                            "rejected (below tablet threshold, likely a "
                            "touchscreen; left with the compositor)");
            }
            if (chosenIndex < 0 && !candidates.empty()) {
                SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                            "Pen tablet: no acceptable tablet yet, "
                            "rescanning (a Bluetooth tablet may connect later)");
            }
        }

        int chosenFd = -1;
        DeviceInfo chosen;
        int extraTablets = 0;
        for (size_t i = 0; i < candidates.size(); i++) {
            if ((int)i == chosenIndex) {
                chosenFd = candidates[i].fd;
                chosen = candidates[i].info;
            }
            else {
                if (candidates[i].info.acceptable) {
                    extraTablets++;
                }
                close(candidates[i].fd);
            }
        }

        if (chosenFd < 0) {
            return;
        }
        scanFailureLogged = false;

        fd = chosenFd;
        device = chosen;
        grabbed = false;
        state = PenState();
        prevFrame = PenState();
        syncStateFromDevice(fd, state);
        prevFrame = state;
        strokeActive = false;
        hoverSent = false;
        haveLastSent = false;
        pendingInitial = true;

        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "Pen tablet: using %s (%s) score %d%s",
                    device.name.c_str(), device.path.c_str(), device.score,
                    extraTablets > 0 ? " (additional pen tablets ignored)" : "");

        if (config.grabWhileStreaming) {
            if (ioctl(fd, EVIOCGRAB, 1) == 0) {
                grabbed = true;
            }
            else {
                SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                            "Pen tablet: EVIOCGRAB failed (%s); continuing ungrabbed, "
                            "the local cursor may also follow the pen", strerror(errno));
            }
        }

        // Report the pen's current position right away so the host cursor is
        // where the pen is before the first stroke.
        emitFrame(true);
        prevFrame = state;
    }

    void closeDevice(bool endStroke)
    {
        if (fd < 0) {
            return;
        }
        if (endStroke) {
            if (strokeActive) {
                sendEvent(LI_TOUCH_EVENT_UP, state, 0.0f);
                strokeActive = false;
            }
            if (hoverSent) {
                sendEvent(LI_TOUCH_EVENT_HOVER_LEAVE, state, 0.0f);
                hoverSent = false;
            }
        }
        if (grabbed) {
            ioctl(fd, EVIOCGRAB, 0);
            grabbed = false;
        }
        close(fd);
        fd = -1;
        haveLastSent = false;
        pendingInitial = false;
    }

    bool readEvents()
    {
        input_event events[64];
        for (;;) {
            ssize_t count = read(fd, events, sizeof(events));
            if (count < 0) {
                return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
            }
            if (count == 0) {
                return false;
            }
            size_t numEvents = (size_t)count / sizeof(input_event);
            for (size_t i = 0; i < numEvents; i++) {
                handleEvent(events[i]);
            }
            if (count < (ssize_t)sizeof(events)) {
                return true;
            }
        }
    }

    void handleEvent(const input_event& event)
    {
        switch (event.type) {
        case EV_ABS:
            switch (event.code) {
            case ABS_X: state.rawX = event.value; break;
            case ABS_Y: state.rawY = event.value; break;
            case ABS_PRESSURE: state.rawPressure = event.value; break;
            case ABS_DISTANCE: state.rawDistance = event.value; break;
            case ABS_TILT_X: state.tiltX = event.value; break;
            case ABS_TILT_Y: state.tiltY = event.value; break;
            default: break;
            }
            break;
        case EV_KEY:
            switch (event.code) {
            case BTN_TOOL_PEN: state.toolPen = event.value != 0; break;
            case BTN_TOOL_RUBBER: state.toolRubber = event.value != 0; break;
            case BTN_TOUCH: state.tipDown = event.value != 0; break;
            case BTN_STYLUS: state.barrelPrimary = event.value != 0; break;
            case BTN_STYLUS2: state.barrelSecondary = event.value != 0; break;
            default: break;
            }
            break;
        case EV_SYN:
            if (event.code == SYN_DROPPED) {
                syncStateFromDevice(fd, state);
                emitFrame(false);
                prevFrame = state;
            }
            else if (event.code == SYN_REPORT) {
                emitFrame(pendingInitial);
                pendingInitial = false;
                prevFrame = state;
            }
            break;
        default:
            break;
        }
    }

    uint8_t penButtons(const PenState& s) const
    {
        bool primary = config.swapBarrelButtons ? s.barrelSecondary : s.barrelPrimary;
        bool secondary = config.swapBarrelButtons ? s.barrelPrimary : s.barrelSecondary;
        uint8_t buttons = 0;
        if (primary) buttons |= LI_PEN_BUTTON_PRIMARY;
        if (secondary) buttons |= LI_PEN_BUTTON_SECONDARY;
        return buttons;
    }

    void sendEvent(uint8_t eventType, const PenState& s, float pressureOrDistance)
    {
        if (!(LiGetHostFeatureFlags() & LI_FF_PEN_TOUCH_EVENTS)) {
            return;
        }
        double nx = PenTabletMath::normalizeAxis(s.rawX, device.xAxis);
        double ny = PenTabletMath::normalizeAxis(s.rawY, device.yAxis);
        double streamAspect = config.streamHeight > 0
            ? (double)config.streamWidth / (double)config.streamHeight : 1.0;
        double outX, outY;
        PenTabletMath::mapPoint(nx, ny,
                                PenTabletMath::tabletAspect(device.xAxis, device.yAxis),
                                streamAspect, config.fitMapping, config.rotate180,
                                outX, outY);
        int tilt = device.hasTilt
            ? PenTabletMath::tiltDegrees(s.tiltX, s.tiltY, device.tiltRangeMax)
            : LI_TILT_UNKNOWN;
        uint8_t toolType = s.toolRubber && !s.toolPen ? LI_TOOL_TYPE_ERASER : LI_TOOL_TYPE_PEN;

        LiSendPenEvent(eventType, toolType, penButtons(s),
                       (float)outX, (float)outY, pressureOrDistance,
                       0.0f, 0.0f, LI_ROT_UNKNOWN, (int8_t)tilt);

        lastSentX = outX;
        lastSentY = outY;
        lastSentPressure = pressureOrDistance;
        lastSentButtons = penButtons(s);
        lastSentTilt = tilt;
        lastSentTool = toolType;
        haveLastSent = true;
    }

    float currentPressure(const PenState& s) const
    {
        double normalized = PenTabletMath::normalizeAxis(s.rawPressure, device.pressureAxis);
        return (float)PenTabletMath::scalePressure(normalized, config.pressurePercent, s.tipDown);
    }

    float hoverDistance(const PenState& s) const
    {
        // Hover events report distance from the surface, like the Android
        // client; without a distance axis it reports 0.
        if (!device.hasDistance) {
            return 0.0f;
        }
        return (float)PenTabletMath::normalizeAxis(s.rawDistance, device.distanceAxis);
    }

    bool changedSinceLastSent(const PenState& s, float pressureOrDistance) const
    {
        if (!haveLastSent) {
            return true;
        }
        double nx = PenTabletMath::normalizeAxis(s.rawX, device.xAxis);
        double ny = PenTabletMath::normalizeAxis(s.rawY, device.yAxis);
        double streamAspect = config.streamHeight > 0
            ? (double)config.streamWidth / (double)config.streamHeight : 1.0;
        double outX, outY;
        PenTabletMath::mapPoint(nx, ny,
                                PenTabletMath::tabletAspect(device.xAxis, device.yAxis),
                                streamAspect, config.fitMapping, config.rotate180,
                                outX, outY);
        int tilt = device.hasTilt
            ? PenTabletMath::tiltDegrees(s.tiltX, s.tiltY, device.tiltRangeMax)
            : LI_TILT_UNKNOWN;
        uint8_t toolType = s.toolRubber && !s.toolPen ? LI_TOOL_TYPE_ERASER : LI_TOOL_TYPE_PEN;
        return outX != lastSentX || outY != lastSentY ||
               pressureOrDistance != lastSentPressure ||
               penButtons(s) != lastSentButtons || tilt != lastSentTilt ||
               toolType != lastSentTool;
    }

    void emitFrame(bool initial)
    {
        if (!desiredActive.load() && !initial) {
            return;
        }

        bool wasInProximity = prevFrame.inProximity();
        bool inProximity = state.inProximity();

        if (!inProximity) {
            if (wasInProximity || hoverSent || strokeActive) {
                if (strokeActive) {
                    sendEvent(LI_TOUCH_EVENT_UP, prevFrame, 0.0f);
                    strokeActive = false;
                }
                if (hoverSent) {
                    sendEvent(LI_TOUCH_EVENT_HOVER_LEAVE, prevFrame, hoverDistance(state));
                    hoverSent = false;
                }
            }
            return;
        }

        bool tipJustDown = state.tipDown && !prevFrame.tipDown;
        bool tipJustUp = !state.tipDown && prevFrame.tipDown;
        bool buttonsChanged = penButtons(state) != penButtons(prevFrame);

        if (initial && state.tipDown) {
            tipJustDown = true;
        }

        if (tipJustDown) {
            sendEvent(LI_TOUCH_EVENT_DOWN, state, currentPressure(state));
            strokeActive = true;
            hoverSent = false;
        }
        else if (tipJustUp) {
            sendEvent(LI_TOUCH_EVENT_UP, state, 0.0f);
            strokeActive = false;
        }
        else if (state.tipDown) {
            float pressure = currentPressure(state);
            if (changedSinceLastSent(state, pressure)) {
                sendEvent(LI_TOUCH_EVENT_MOVE, state, pressure);
            }
        }
        else {
            // Hovering. Barrel-button changes are always sent (they are how
            // right-click drags start); plain hover motion follows the setting.
            float distance = hoverDistance(state);
            if ((config.sendHover || buttonsChanged) &&
                (initial || !wasInProximity || changedSinceLastSent(state, distance))) {
                sendEvent(LI_TOUCH_EVENT_HOVER, state, distance);
                hoverSent = true;
            }
        }
    }

    PenTabletConfig config;
    std::thread thread;
    bool threadStarted = false;
    bool disabledLogged = false;
    std::atomic<bool> desiredActive{false};
    std::atomic<bool> stopRequested{false};
    int wakePipe[2] = {-1, -1};

    // Reader-thread-only state below.
    int fd = -1;
    bool grabbed = false;
    bool scanFailureLogged = false;
    bool hostSupported = false;
    std::string lastScanSignature;
    DeviceInfo device;
    PenState state;
    PenState prevFrame;
    bool strokeActive = false;
    bool hoverSent = false;
    bool pendingInitial = false;
    bool haveLastSent = false;
    double lastSentX = 0.0;
    double lastSentY = 0.0;
    float lastSentPressure = 0.0f;
    uint8_t lastSentButtons = 0;
    int lastSentTilt = 0;
    uint8_t lastSentTool = 0;
};

PenTabletForwarder::PenTabletForwarder(const PenTabletConfig& config)
    : m_Impl(new Impl(config))
{
}

PenTabletForwarder::~PenTabletForwarder() = default;

void PenTabletForwarder::setActive(bool active)
{
    m_Impl->setActive(active);
}

void PenTabletForwarder::shutdown()
{
    m_Impl->shutdown();
}

#else // !__linux__

struct PenTabletForwarder::Impl {
};

PenTabletForwarder::PenTabletForwarder(const PenTabletConfig&)
    : m_Impl(new Impl())
{
}

PenTabletForwarder::~PenTabletForwarder() = default;

void PenTabletForwarder::setActive(bool)
{
}

void PenTabletForwarder::shutdown()
{
}

#endif
