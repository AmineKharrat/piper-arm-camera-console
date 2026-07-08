// cam_grab.cpp — headless Percipio grabber for the Piper webapp (camport4 / libtycam 4.x)
//
// Opens a Percipio depth camera by IP, fetches frames, and writes PNGs that the
// Flask webapp serves:  <out>/cam_color.png, cam_depth_color.png, cam_depth_raw.png, cam_ir.png
//
// Replaces the old camport3 FetchHeadless (libtycam 3.6.75 could not read this
// camera's device description — fw R3.13.91 needs libtycam 4.x).
//
// Unlike the SDK sample it does NOT abort if the depth component refuses image-mode
// enumeration; it just enables depth with its current/default mode.
//
// Usage: cam_grab [-ip 192.168.7.10] [-out /tmp] [-n 10] [-loop] [-period 0.0]
//   default: single-shot, grab N frames (lets exposure settle), save, exit.
//   -loop:   stay open and refresh the PNGs continuously until killed.
//   -period: min seconds between depth/IR saves in loop mode; color is always
//            saved every frame (the face tracker needs the full frame rate).

#include "TYApi.h"
#include "TYImageProc.h"

#include <opencv2/opencv.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <vector>
#include <unistd.h>

static const char* TAG = "[cam_grab]";
#define LOG(...)  do { fprintf(stdout, __VA_ARGS__); fprintf(stdout, "\n"); fflush(stdout); } while (0)
#define WARN(...) do { fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); fflush(stderr); } while (0)

// Run a TYApi call; log non-OK but keep going. Returns the status.
static inline TY_STATUS chk(TY_STATUS s, const char* what) {
    if (s != TY_STATUS_OK) WARN("%s %s -> err %d", TAG, what, s);
    return s;
}
#define CHK(call) chk((call), #call)

// Wrap a raw pixel buffer (already in a standard format) as a cloned cv::Mat.
// camport4 GigE cameras report PFNC pixel formats (TYPixelFormat*), e.g. this
// GM461 emits Mono8 (IR), Coord3D_C16 (depth), BGR8 (color). The legacy
// TY_PIXEL_FORMAT_* codes are kept too for older devices.
static cv::Mat wrap_mat(const void* data, uint32_t w, uint32_t h, TYPixFmt fmt) {
    if (!data || w == 0 || h == 0) return cv::Mat();
    switch (fmt) {
        case TYPixelFormatMono8:
        case TY_PIXEL_FORMAT_MONO:
            return cv::Mat((int)h, (int)w, CV_8UC1, (void*)data).clone();
        case TYPixelFormatCoord3D_C16:
        case TY_PIXEL_FORMAT_MONO16:
        case TY_PIXEL_FORMAT_DEPTH16:
            return cv::Mat((int)h, (int)w, CV_16UC1, (void*)data).clone();
        case TYPixelFormatBGR8:
        case TY_PIXEL_FORMAT_BGR:
            return cv::Mat((int)h, (int)w, CV_8UC3, (void*)data).clone();
        case TYPixelFormatRGB8:
        case TY_PIXEL_FORMAT_RGB: {
            cv::Mat rgb((int)h, (int)w, CV_8UC3, (void*)data), bgr;
            cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
            return bgr;
        }
    }
    // Generic fallback by PFNC bits-per-pixel field (bits 23:16): 8->mono8,
    // 16->mono16, 24->bgr8. Catches related formats from other Percipio models.
    switch ((fmt >> 16) & 0xFF) {
        case 8:  return cv::Mat((int)h, (int)w, CV_8UC1,  (void*)data).clone();
        case 16: return cv::Mat((int)h, (int)w, CV_16UC1, (void*)data).clone();
        case 24: return cv::Mat((int)h, (int)w, CV_8UC3,  (void*)data).clone();
    }
    WARN("%s unhandled pixel format 0x%x (%ux%u)", TAG, (unsigned)fmt, w, h);
    return cv::Mat();
}

// Decode one TY_IMAGE_DATA into a cv::Mat (handles Bayer/JPEG/YUV via libtyimgproc).
static cv::Mat decode_to_mat(const TY_IMAGE_DATA& img) {
    TYImageInfo in;
    in.width    = img.width;
    in.height   = img.height;
    in.format   = img.pixelFormat;
    in.dataSize = img.size;
    in.data     = img.buffer;

    uint32_t destSize = 0;
    TYDecodeError e = TYGetDecodeBufferSize(&in, &destSize, TY_OUTPUT_FORMAT_AUTO);
    if (e == TY_DECODE_SUCCESS) {
        std::vector<uint8_t> buf(destSize);
        TYDecodeResult r;
        TYDecodeError de = TYDecodeImage(&in, TY_OUTPUT_FORMAT_AUTO, buf.data(), destSize, &r);
        if (de != TY_DECODE_SUCCESS) { WARN("%s TYDecodeImage err %d", TAG, de); return cv::Mat(); }
        return wrap_mat(buf.data(), r.width, r.height, r.format);
    }
    if (e == TY_DECODE_NO_DECODE_NEEDED) {
        return wrap_mat(img.buffer, img.width, img.height, img.pixelFormat);
    }
    WARN("%s TYGetDecodeBufferSize err %d (comp 0x%x fmt 0x%x)", TAG, e,
         (unsigned)img.componentID, (unsigned)img.pixelFormat);
    return cv::Mat();
}

static bool g_color = false, g_depth = false, g_ir = false;

// Write via tmp+rename so readers polling the file (face tracker at 15 Hz, the web UI)
// never see a partially written PNG.
static void imwrite_atomic(const std::string& path, const cv::Mat& m) {
    std::string tmp = path + ".tmp.png";
    if (cv::imwrite(tmp, m)) std::rename(tmp.c_str(), path.c_str());
}

static void save_image(const TY_IMAGE_DATA& img, const std::string& out) {
    cv::Mat m = decode_to_mat(img);
    if (m.empty()) return;
    switch (img.componentID) {
        case TY_COMPONENT_RGB_CAM:
            imwrite_atomic(out + "/cam_color.png", m);
            g_color = true;
            break;
        case TY_COMPONENT_IR_CAM_LEFT:
            imwrite_atomic(out + "/cam_ir.png", m);
            g_ir = true;
            break;
        case TY_COMPONENT_DEPTH_CAM: {
            imwrite_atomic(out + "/cam_depth_raw.png", m);   // 16-bit, depth in mm * scale_unit
            cv::Mat mask = (m > 0), d8, dc;
            double mn = 0, mx = 0;
            cv::minMaxLoc(m, &mn, &mx, NULL, NULL, mask);
            m.convertTo(d8, CV_8U, mx > 0 ? 255.0 / mx : 1.0);
            cv::applyColorMap(d8, dc, cv::COLORMAP_JET);
            dc.setTo(cv::Scalar(0, 0, 0), ~mask);          // invalid pixels -> black
            imwrite_atomic(out + "/cam_depth_color.png", dc);
            g_depth = true;
            break;
        }
        default:
            break;
    }
}

int main(int argc, char* argv[]) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    std::string ip = "192.168.7.10";
    std::string out = "/tmp";
    int nframes = 10;
    bool loop = false;
    double period = 0.0;
    bool want_color = true, want_ir = true, want_depth = true;

    for (int i = 1; i < argc; i++) {
        if      (!strcmp(argv[i], "-ip")     && i + 1 < argc) ip = argv[++i];
        else if (!strcmp(argv[i], "-out")    && i + 1 < argc) out = argv[++i];
        else if (!strcmp(argv[i], "-n")      && i + 1 < argc) nframes = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-period") && i + 1 < argc) period = atof(argv[++i]);
        else if (!strcmp(argv[i], "-loop")) loop = true;
        else if (!strcmp(argv[i], "-color=off")) want_color = false;
        else if (!strcmp(argv[i], "-ir=off"))    want_ir = false;
        else if (!strcmp(argv[i], "-depth=off")) want_depth = false;
        else if (!strcmp(argv[i], "-h")) {
            LOG("Usage: cam_grab [-ip %s] [-out %s] [-n %d] [-loop] [-period sec]"
                " [-color=off] [-ir=off] [-depth=off]", ip.c_str(), out.c_str(), nframes);
            return 0;
        }
    }

    CHK(TYInitLib());
    TY_VERSION_INFO ver;
    TYLibVersion(&ver);
    LOG("%s libtycam %d.%d.%d  ip=%s out=%s mode=%s", TAG,
        ver.major, ver.minor, ver.patch, ip.c_str(), out.c_str(), loop ? "loop" : "single-shot");

    // --- open device by IP (iterate interfaces, same as SimpleView_OpenWithIP) ---
    TYUpdateInterfaceList();
    uint32_t nif = 0;
    TYGetInterfaceNumber(&nif);
    std::vector<TY_INTERFACE_INFO> ifaces(nif);
    if (nif) TYGetInterfaceList(&ifaces[0], nif, &nif);

    TY_INTERFACE_HANDLE hIface = NULL;
    TY_DEV_HANDLE hDev = NULL;
    bool opened = false;
    for (uint32_t i = 0; i < nif; i++) {
        if (TYOpenInterface(ifaces[i].id, &hIface) != TY_STATUS_OK) continue;
        if (TYOpenDeviceWithIP(hIface, ip.c_str(), &hDev) == TY_STATUS_OK) { opened = true; break; }
        TYCloseInterface(hIface);
        hIface = NULL;
    }
    if (!opened) { WARN("%s could not open camera at %s", TAG, ip.c_str()); TYDeinitLib(); return 2; }
    LOG("%s opened camera %s", TAG, ip.c_str());

    // --- enable components ---
    TY_COMPONENT_ID comps = 0;
    CHK(TYGetComponentIDs(hDev, &comps));
    CHK(TYDisableComponents(hDev, comps));

    if (want_color && (comps & TY_COMPONENT_RGB_CAM)) {
        if (CHK(TYEnableComponents(hDev, TY_COMPONENT_RGB_CAM)) == TY_STATUS_OK)
            LOG("%s + color", TAG);
    }
    if (want_ir && (comps & TY_COMPONENT_IR_CAM_LEFT)) {
        if (CHK(TYEnableComponents(hDev, TY_COMPONENT_IR_CAM_LEFT)) == TY_STATUS_OK)
            LOG("%s + ir(left)", TAG);
    }
    if (want_depth && (comps & TY_COMPONENT_DEPTH_CAM)) {
        // NB: do NOT enumerate TY_ENUM_IMAGE_MODE here — this camera NAKs it (err -1001)
        // and the SDK sample would abort. Enabling with the current/default mode works.
        if (CHK(TYEnableComponents(hDev, TY_COMPONENT_DEPTH_CAM)) == TY_STATUS_OK)
            LOG("%s + depth (default mode)", TAG);
    }

    // disable hardware trigger so the camera free-runs
    bool hasTrig = false;
    if (TYHasFeature(hDev, TY_COMPONENT_DEVICE, TY_STRUCT_TRIGGER_PARAM_EX, &hasTrig) == TY_STATUS_OK && hasTrig) {
        TY_TRIGGER_PARAM_EX t;
        memset(&t, 0, sizeof(t));
        t.mode = TY_TRIGGER_MODE_OFF;
        CHK(TYSetStruct(hDev, TY_COMPONENT_DEVICE, TY_STRUCT_TRIGGER_PARAM_EX, &t, sizeof(t)));
    }

    // --- buffers ---
    uint32_t frameSize = 0;
    if (CHK(TYGetFrameBufferSize(hDev, &frameSize)) != TY_STATUS_OK || frameSize == 0) {
        WARN("%s bad frame buffer size", TAG); TYCloseDevice(hDev); TYCloseInterface(hIface); TYDeinitLib(); return 3;
    }
    std::vector<char> b0(frameSize), b1(frameSize);
    CHK(TYEnqueueBuffer(hDev, b0.data(), frameSize));
    CHK(TYEnqueueBuffer(hDev, b1.data(), frameSize));

    if (CHK(TYStartCapture(hDev)) != TY_STATUS_OK) {
        WARN("%s start capture failed", TAG); TYCloseDevice(hDev); TYCloseInterface(hIface); TYDeinitLib(); return 4;
    }
    LOG("%s capturing...", TAG);

    int saved = 0;
    double last_save = 0;
    TY_FRAME_DATA frame;
    for (int idx = 0; loop || idx < nframes; idx++) {
        if (TYFetchFrame(hDev, &frame, 5000) != TY_STATUS_OK) {
            WARN("%s fetch timeout", TAG);
            continue;
        }
        double now = (double)cv::getTickCount() / cv::getTickFrequency();
        // -period throttles only the heavy depth/IR PNG encodes; color is saved on EVERY
        // fetched frame — the face tracker needs the full camera frame rate.
        bool do_save = !loop || period <= 0 || (now - last_save) >= period;
        for (int i = 0; i < frame.validCount; i++) {
            if (frame.image[i].status != TY_STATUS_OK) continue;
            if (do_save || frame.image[i].componentID == TY_COMPONENT_RGB_CAM)
                save_image(frame.image[i], out);
        }
        if (do_save) {
            last_save = now;
            saved++;
        }
        CHK(TYEnqueueBuffer(hDev, frame.userBuffer, frame.bufferSize));
    }

    CHK(TYStopCapture(hDev));
    CHK(TYCloseDevice(hDev));
    CHK(TYCloseInterface(hIface));
    CHK(TYDeinitLib());
    LOG("%s done: %d save-cycles  (color=%d depth=%d ir=%d)", TAG, saved, g_color, g_depth, g_ir);
    return (g_color || g_depth || g_ir) ? 0 : 5;
}
