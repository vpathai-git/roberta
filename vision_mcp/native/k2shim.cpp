// Minimal C interface over libfreenect2 so Python can read Kinect v2 frames via ctypes.
// One device, one process. Not thread-safe: call from a single thread.

#include <libfreenect2/frame_listener_impl.h>
#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/logger.h>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/registration.h>

#include <cstdint>
#include <cstring>
#include <string>

namespace {
const int COLOR_W = 1920, COLOR_H = 1080;
const int DEPTH_W = 512, DEPTH_H = 424;
const int BIG_H = 1082;  // libfreenect2 pads the colour-aligned depth map by one row top and bottom

libfreenect2::Freenect2 *g_ctx = nullptr;
libfreenect2::Freenect2Device *g_dev = nullptr;
libfreenect2::SyncMultiFrameListener *g_listener = nullptr;
libfreenect2::Registration *g_reg = nullptr;
libfreenect2::Frame *g_undistorted = nullptr, *g_registered = nullptr, *g_bigdepth = nullptr;
int g_color_format = 0;
std::string g_serial;
}  // namespace

extern "C" {

void k2_close();

// pipeline: "cpu" or "cl". Returns 0 on success, negative on failure.
int k2_open(const char *pipeline_name) {
  if (g_dev) return -1;
  libfreenect2::setGlobalLogger(libfreenect2::createConsoleLogger(libfreenect2::Logger::Warning));

  g_ctx = new libfreenect2::Freenect2();
  if (g_ctx->enumerateDevices() == 0) {
    k2_close();
    return -2;
  }
  g_serial = g_ctx->getDefaultDeviceSerialNumber();

  libfreenect2::PacketPipeline *pipeline = nullptr;
  std::string name = pipeline_name ? pipeline_name : "cpu";
  if (name == "cpu") {
    pipeline = new libfreenect2::CpuPacketPipeline();
#ifdef LIBFREENECT2_WITH_OPENCL_SUPPORT
  } else if (name == "cl") {
    pipeline = new libfreenect2::OpenCLPacketPipeline(-1);
#endif
  } else {
    k2_close();
    return -3;
  }

  g_dev = g_ctx->openDevice(g_serial, pipeline);  // takes ownership of pipeline
  if (!g_dev) {
    k2_close();
    return -4;
  }

  g_listener = new libfreenect2::SyncMultiFrameListener(libfreenect2::Frame::Color |
                                                        libfreenect2::Frame::Depth);
  g_dev->setColorFrameListener(g_listener);
  g_dev->setIrAndDepthFrameListener(g_listener);
  if (!g_dev->start()) {
    k2_close();
    return -5;
  }

  g_reg = new libfreenect2::Registration(g_dev->getIrCameraParams(), g_dev->getColorCameraParams());
  g_undistorted = new libfreenect2::Frame(DEPTH_W, DEPTH_H, 4);
  g_registered = new libfreenect2::Frame(DEPTH_W, DEPTH_H, 4);
  g_bigdepth = new libfreenect2::Frame(COLOR_W, BIG_H, 4);
  return 0;
}

// Waits for the next colour+depth pair and copies it out.
//   color:    1920*1080*4 bytes (BGRX or RGBX, see k2_color_format)
//   depth:    512*424 floats, millimetres, 0 = no reading            (may be NULL)
//   bigdepth: 1920*1082 floats, millimetres, depth mapped onto the
//             colour image; rows 0 and 1081 are padding; inf = no reading (may be NULL)
// Returns 0 on success, 1 on timeout, negative if not open.
int k2_grab(uint8_t *color, float *depth, float *bigdepth, int timeout_ms) {
  if (!g_dev || !g_listener) return -1;
  libfreenect2::FrameMap frames;
  if (!g_listener->waitForNewFrame(frames, timeout_ms)) return 1;

  libfreenect2::Frame *rgb = frames[libfreenect2::Frame::Color];
  libfreenect2::Frame *dep = frames[libfreenect2::Frame::Depth];
  g_color_format = static_cast<int>(rgb->format);

  if (color) std::memcpy(color, rgb->data, static_cast<size_t>(COLOR_W) * COLOR_H * 4);
  if (depth) std::memcpy(depth, dep->data, static_cast<size_t>(DEPTH_W) * DEPTH_H * 4);
  if (bigdepth) {
    g_reg->apply(rgb, dep, g_undistorted, g_registered, true, g_bigdepth);
    std::memcpy(bigdepth, g_bigdepth->data, static_cast<size_t>(COLOR_W) * BIG_H * 4);
  }
  g_listener->release(frames);
  return 0;
}

// 4 = BGRX, 5 = RGBX (libfreenect2::Frame::Format). Valid after the first k2_grab.
int k2_color_format() { return g_color_format; }

const char *k2_serial() { return g_serial.c_str(); }

// Colour camera intrinsics, in pixels of the 1920x1080 image.
int k2_color_intrinsics(float *fx, float *fy, float *cx, float *cy) {
  if (!g_dev) return -1;
  libfreenect2::Freenect2Device::ColorCameraParams p = g_dev->getColorCameraParams();
  *fx = p.fx;
  *fy = p.fy;
  *cx = p.cx;
  *cy = p.cy;
  return 0;
}

void k2_close() {
  if (g_dev) {
    g_dev->stop();
    g_dev->close();
    delete g_dev;
    g_dev = nullptr;
  }
  delete g_reg;
  g_reg = nullptr;
  delete g_undistorted;
  g_undistorted = nullptr;
  delete g_registered;
  g_registered = nullptr;
  delete g_bigdepth;
  g_bigdepth = nullptr;
  delete g_listener;
  g_listener = nullptr;
  delete g_ctx;
  g_ctx = nullptr;
}

}  // extern "C"
