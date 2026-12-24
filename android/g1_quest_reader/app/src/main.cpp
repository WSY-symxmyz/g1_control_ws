// G1 Quest Reader. Independent head and controller poses in one tracking space,
// sent over authenticated UDP and mirrored to logcat. The original head-relative
// Oculus Reader line is kept as a USB fallback.
// Only the runtime's reconstruction layer is submitted. No camera buffers are read.
#include <android/log.h>
#include <android_native_app_glue.h>
#include <fstream>
#include "XrApp.h"
#include "g1_link.hpp"

using Frame = OVRFW::ovrApplFrameIn;
constexpr auto tag = "G1QuestPose";
constexpr auto statusTag = "G1QuestReader";
constexpr auto frameTag = "G1QuestFrame";
static std::string dataPath;

static void status(const char* text) { __android_log_write(ANDROID_LOG_INFO, statusTag, text); }

static void base64(const uint8_t* in, size_t n, char* out) {
    constexpr auto c = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    for (size_t i = 0; i < n; i += 3) {
        uint32_t v = in[i] << 16 | (i + 1 < n ? in[i + 1] << 8 : 0) | (i + 2 < n ? in[i + 2] : 0);
        *out++ = c[v >> 18];
        *out++ = c[v >> 12 & 63];
        *out++ = i + 1 < n ? c[v >> 6 & 63] : '=';
        *out++ = i + 2 < n ? c[v & 63] : '=';
    }
    *out = 0;
}

class Reader : public OVRFW::XrApp {
    XrPassthroughFB passthrough = XR_NULL_HANDLE;
    XrPassthroughLayerFB layer = XR_NULL_HANDLE;
    PFN_xrDestroyPassthroughFB destroy = nullptr;
    PFN_xrDestroyPassthroughLayerFB destroyLayer = nullptr;
    bool focused = false;
    bool valid = false;
    g1::Link link;
    uint32_t generation = 1, stops = 0;
    uint64_t frames = 0;
    bool stopHeld = false;
    XrAction haptic = XR_NULL_HANDLE;
    uint32_t hapticSeen = 0;
    int pulses = 0, hands = 0;
    int64_t pulseLength = 0, pulseGap = 0, nextPulse = 0;

    // engaged: one short. calibrated: two short. warning: three short. stop: one long.
    void updateHaptics() {
        const uint32_t status = link.haptic_status();
        const int64_t now = g1::now_ns();
        if (status >> 16 != hapticSeen >> 16) {
            const int kind = status >> 8 & 255;
            hands = status & 3;
            pulses = kind == 2 ? 2 : kind == 3 ? 3 : 1;
            pulseLength = kind == 4 ? 600000000 : 80000000;
            pulseGap = pulseLength + 90000000;
            nextPulse = now;
            // A counter from an earlier session is not an event.
            if (!hapticSeen && status >> 16 != 1) pulses = 0;
        }
        hapticSeen = status;
        if (pulses <= 0 || now < nextPulse || !haptic) return;
        --pulses;
        nextPulse = now + pulseGap;
        for (int side = 0; side < 2; ++side) {
            if (!(hands >> side & 1)) continue;
            XrHapticActionInfo info{XR_TYPE_HAPTIC_ACTION_INFO};
            info.action = haptic;
            info.subactionPath = side ? RightHandPath : LeftHandPath;
            XrHapticVibration vibration{XR_TYPE_HAPTIC_VIBRATION};
            vibration.duration = pulseLength;
            vibration.frequency = XR_FREQUENCY_UNSPECIFIED;
            vibration.amplitude = .7f;
            xrApplyHapticFeedback(GetSession(), &info,
                                  reinterpret_cast<const XrHapticBaseHeader*>(&vibration));
        }
    }

    // link.conf is written over authorized USB debugging. The key is never logged.
    void startLink() {
        std::ifstream file(dataPath + "/link.conf");
        std::vector<std::string> peers;
        uint8_t key[32]{};
        bool keyed = false;
        int port = g1::kPort;
        for (std::string line; std::getline(file, line);) {
            const auto cut = line.find('=');
            if (cut == std::string::npos) continue;
            const auto name = line.substr(0, cut), value = line.substr(cut + 1);
            if (name == "key" && value.size() == 64 &&
                value.find_first_not_of("0123456789abcdef") == std::string::npos) {
                for (int i = 0; i < 32; ++i)
                    key[i] = uint8_t(strtoul(value.substr(2 * i, 2).c_str(), nullptr, 16));
                keyed = true;
            } else if (name == "peer") peers.push_back(value);
            else if (name == "port") port = atoi(value.c_str());
        }
        if (!keyed || port < 1024 || port > 65535) status("UDP off. Pair over USB first");
        else if (link.start(key, peers, uint16_t(port), status)) status("UDP searching for paired PC");
        else status("UDP socket failed");
        crypto_wipe(key, sizeof key);
    }

    static g1::Pose convert(const XrPosef& p) {
        return {{p.position.x, p.position.y, p.position.z},
                {p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w}};
    }

    static uint32_t bits(XrSpaceLocationFlags f, uint32_t validBit, uint32_t trackedBit) {
        constexpr auto v = XR_SPACE_LOCATION_POSITION_VALID_BIT | XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
        constexpr auto t = XR_SPACE_LOCATION_POSITION_TRACKED_BIT | XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT;
        return ((f & v) == v ? validBit : 0) | ((f & t) == t ? trackedBit : 0);
    }

    void sendState() {
        g1::Sample s;
        s.sample_ns = g1::now_ns();
        s.space_generation = generation;
        s.stop_count = stops;
        publish(s);
    }

    void publish(const g1::Sample& s) {
        link.submit(s);
        char text[24 + 4 * ((sizeof s + 2) / 3) + 1];
        const int n = snprintf(text, 24, "%llu ", static_cast<unsigned long long>(++frames));
        base64(reinterpret_cast<const uint8_t*>(&s), sizeof s, text + n);
        __android_log_write(ANDROID_LOG_INFO, frameTag, text);
    }

    void sendFrame(const Frame& in) {
        g1::Sample s;
        const XrTime at = ToXrTime(in.PredictedDisplayTime);
        s.sample_ns = g1::now_ns();
        s.predicted_ns = at;
        s.space_generation = generation;
        s.flags = g1::FOCUSED | (GetStageSpace() != XR_NULL_HANDLE ? g1::STAGE : 0);
        const auto h = GetSpaceLocVel(GetHeadSpace(), at).loc;
        s.head = convert(h.pose);
        s.flags |= bits(h.locationFlags, g1::HEAD_VALID, g1::HEAD_TRACKED);
        if (ActionPoseIsActive(GripPoseAction, LeftHandPath)) {
            const auto l = GetSpaceLocVel(LeftControllerGripSpace, at).loc;
            s.left = convert(l.pose);
            s.flags |= bits(l.locationFlags, g1::LEFT_VALID, g1::LEFT_TRACKED);
        }
        if (ActionPoseIsActive(GripPoseAction, RightHandPath)) {
            const auto r = GetSpaceLocVel(RightControllerGripSpace, at).loc;
            s.right = convert(r.pose);
            s.flags |= bits(r.locationFlags, g1::RIGHT_VALID, g1::RIGHT_TRACKED);
        }
        const auto b = in.AllButtons;
        s.buttons = (b & Frame::kButtonA ? g1::A : 0) | (b & Frame::kButtonB ? g1::B : 0) |
            (b & Frame::kButtonX ? g1::X : 0) | (b & Frame::kButtonY ? g1::Y : 0) |
            (b & Frame::kButtonMenu ? g1::MENU : 0) |
            (b & Frame::kButtonLeftThumbStick ? g1::LSTICK : 0) |
            (b & Frame::kButtonRightThumbStick ? g1::RSTICK : 0);
        const bool stop = s.buttons & g1::A;
        if (stop && !stopHeld) ++stops;
        stopHeld = stop;
        s.stop_count = stops;
        s.lhand = {{in.LeftRemoteJoystick.x, in.LeftRemoteJoystick.y},
                   in.LeftRemoteIndexTrigger, in.LeftRemoteGripTrigger};
        s.rhand = {{in.RightRemoteJoystick.x, in.RightRemoteJoystick.y},
                   in.RightRemoteIndexTrigger, in.RightRemoteGripTrigger};
        publish(s);
    }

    void invalidate() {
        if (valid) __android_log_write(ANDROID_LOG_INFO, tag, "&");
        valid = false;
    }

    template<class T> bool load(const char* name, T& fn) {
        auto rc = xrGetInstanceProcAddr(GetInstance(), name,
                                        reinterpret_cast<PFN_xrVoidFunction*>(&fn));
        if (XR_SUCCEEDED(rc) && fn) return true;
        __android_log_print(ANDROID_LOG_ERROR, statusTag, "%s failed %d", name, int(rc));
        return false;
    }

public:
    Reader() {
        OpenXRVersion = XR_API_VERSION_1_1;
        BackgroundColor = OVR::Vector4f(0, 0, 0, 0);
    }

    std::vector<const char*> GetExtensions() override {
        auto extensions = XrApp::GetExtensions();
        extensions.push_back(XR_FB_PASSTHROUGH_EXTENSION_NAME);
        return extensions;
    }

    std::unordered_map<XrPath, std::vector<XrActionSuggestedBinding>> GetSuggestedBindings(
        XrInstance instance) override {
        auto bindings = XrApp::GetSuggestedBindings(instance);
        XrPath both[2] = {LeftHandPath, RightHandPath};
        haptic = CreateAction(BaseActionSet, XR_ACTION_TYPE_VIBRATION_OUTPUT, "vibration", nullptr, 2, both);
        XrPath touch = XR_NULL_PATH;
        xrStringToPath(instance, "/interaction_profiles/oculus/touch_controller", &touch);
        for (auto* path : {"/user/hand/left/output/haptic", "/user/hand/right/output/haptic"})
            bindings[touch].push_back(ActionSuggestedBinding(haptic, path));
        return bindings;
    }

    bool SessionInit() override {
        PFN_xrCreatePassthroughFB create = nullptr;
        PFN_xrCreatePassthroughLayerFB createLayer = nullptr;
        if (!load("xrCreatePassthroughFB", create) ||
            !load("xrCreatePassthroughLayerFB", createLayer) ||
            !load("xrDestroyPassthroughFB", destroy) ||
            !load("xrDestroyPassthroughLayerFB", destroyLayer)) return false;
        XrPassthroughCreateInfoFB info{XR_TYPE_PASSTHROUGH_CREATE_INFO_FB};
        info.flags = XR_PASSTHROUGH_IS_RUNNING_AT_CREATION_BIT_FB;
        auto rc = create(GetSession(), &info, &passthrough);
        if (XR_SUCCEEDED(rc)) {
            XrPassthroughLayerCreateInfoFB ci{XR_TYPE_PASSTHROUGH_LAYER_CREATE_INFO_FB};
            ci.passthrough = passthrough;
            ci.flags = XR_PASSTHROUGH_IS_RUNNING_AT_CREATION_BIT_FB;
            ci.purpose = XR_PASSTHROUGH_LAYER_PURPOSE_RECONSTRUCTION_FB;
            rc = createLayer(GetSession(), &ci, &layer);
        }
        if (XR_FAILED(rc)) {
            __android_log_print(ANDROID_LOG_ERROR, statusTag, "Passthrough failed %d", int(rc));
            SessionEnd();
            return false;
        }
        __android_log_write(ANDROID_LOG_INFO, statusTag, "Reconstruction layer ready");
        if (!GetStageSpace()) GetCurrentSpace() = GetLocalSpace();
        startLink();
        return true;
    }

    void SessionStateChanged(XrSessionState state) override {
        focused = state == XR_SESSION_STATE_FOCUSED;
        if (!focused) {
            invalidate();
            sendState();
        }
        __android_log_print(ANDROID_LOG_INFO, statusTag, "Session state %d", int(state));
    }

    void AppHandleEvent(XrEventDataBaseHeader* event) override {
        if (event->type != XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING) return;
        ++generation;
        status("Reference space changed. Recalibrate");
    }

    void SessionEnd() override {
        invalidate();
        focused = false;
        sendState();
        link.stop();
        if (layer) destroyLayer(layer);
        layer = XR_NULL_HANDLE;
        if (passthrough) destroy(passthrough);
        passthrough = XR_NULL_HANDLE;
    }

    // No scene, UI or eye textures. Replace the projection with passthrough.
    void AppRenderFrame(const Frame&, OVRFW::ovrRendererOutput&) override {}
    void ProjectionAddLayer(xrCompositorLayerUnion* layers, int& count) override {
        if (!layer) return;
        XrCompositionLayerPassthroughFB pt{XR_TYPE_COMPOSITION_LAYER_PASSTHROUGH_FB};
        pt.space = XR_NULL_HANDLE;
        pt.layerHandle = layer;
        layers[count++].Passthrough = pt;
    }

    void Update(const Frame& in) override {
        if (focused && layer) {
            sendFrame(in);
            updateHaptics();
        }
        if (!focused || !layer || !in.LeftRemoteTracked || !in.RightRemoteTracked) {
            invalidate();
            return;
        }
        const auto inverse = OVR::Matrix4f(in.HeadPose).Inverted();
        char left[512], right[512];
        (inverse * OVR::Matrix4f(in.LeftRemotePose)).ToString(left, sizeof left);
        (inverse * OVR::Matrix4f(in.RightRemotePose)).ToString(right, sizeof right);
        __android_log_print(ANDROID_LOG_INFO, tag,
            "l:%s|r:%s&R,%s%srightJS %f %f,rightTrig %f,rightGrip %f,"
            "L,%s%sleftJS %f %f,leftTrig %f,leftGrip %f",
            left, right, in.AllButtons & Frame::kButtonA ? "A," : "",
            in.AllButtons & Frame::kButtonB ? "B," : "",
            in.RightRemoteJoystick.x, in.RightRemoteJoystick.y,
            in.RightRemoteIndexTrigger, in.RightRemoteGripTrigger,
            in.AllButtons & Frame::kButtonX ? "X," : "",
            in.AllButtons & Frame::kButtonY ? "Y," : "",
            in.LeftRemoteJoystick.x, in.LeftRemoteJoystick.y,
            in.LeftRemoteIndexTrigger, in.LeftRemoteGripTrigger);
        valid = true;
    }
};

void android_main(struct android_app* app) {
    if (app->activity->externalDataPath) dataPath = app->activity->externalDataPath;
    std::make_unique<Reader>()->Run(app);
}
