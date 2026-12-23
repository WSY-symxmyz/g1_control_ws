// G1 Quest Reader. Oculus Reader-compatible head-relative controller packets.
// Only the runtime's reconstruction layer is submitted. No camera buffers are read.
#include <android/log.h>
#include "XrApp.h"

using Frame = OVRFW::ovrApplFrameIn;
constexpr auto tag = "G1QuestPose";
constexpr auto statusTag = "G1QuestReader";

class Reader : public OVRFW::XrApp {
    XrPassthroughFB passthrough = XR_NULL_HANDLE;
    XrPassthroughLayerFB layer = XR_NULL_HANDLE;
    PFN_xrDestroyPassthroughFB destroy = nullptr;
    PFN_xrDestroyPassthroughLayerFB destroyLayer = nullptr;
    bool focused = false;
    bool valid = false;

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
        return true;
    }

    void SessionStateChanged(XrSessionState state) override {
        focused = state == XR_SESSION_STATE_FOCUSED;
        if (!focused) invalidate();
        __android_log_print(ANDROID_LOG_INFO, statusTag, "Session state %d", int(state));
    }

    void SessionEnd() override {
        invalidate();
        focused = false;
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
ENTRY_POINT(Reader)
