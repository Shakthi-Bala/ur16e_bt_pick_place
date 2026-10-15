#include "urbt_sim/camera.hpp"

#include "urbt_sim/world.hpp"

#include <EGL/egl.h>

#include <cmath>
#include <stdexcept>

namespace urbt::sim {
namespace {

// One surfaceless EGL context per process, created on first use.
void makeEglContextCurrent() {
  static bool ready = false;
  if (ready) return;
  EGLDisplay display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
  if (display == EGL_NO_DISPLAY || !eglInitialize(display, nullptr, nullptr)) {
    throw std::runtime_error("EGL: no display (set EGL_PLATFORM=surfaceless for headless)");
  }
  const EGLint attribs[] = {EGL_SURFACE_TYPE, EGL_PBUFFER_BIT,
                            EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8,
                            EGL_ALPHA_SIZE, 8, EGL_DEPTH_SIZE, 24,
                            EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT, EGL_NONE};
  EGLConfig config;
  EGLint n = 0;
  if (!eglChooseConfig(display, attribs, &config, 1, &n) || n < 1) {
    throw std::runtime_error("EGL: no suitable config");
  }
  eglBindAPI(EGL_OPENGL_API);
  EGLContext ctx = eglCreateContext(display, config, EGL_NO_CONTEXT, nullptr);
  if (ctx == EGL_NO_CONTEXT || !eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, ctx)) {
    throw std::runtime_error("EGL: cannot make a surfaceless context current");
  }
  ready = true;
}

}  // namespace

RgbdCamera::RgbdCamera(const mjModel* m, const std::string& camera, int width, int height)
    : width_(width), height_(height) {
  cam_id_ = mj_name2id(m, mjOBJ_CAMERA, camera.c_str());
  if (cam_id_ < 0) throw std::runtime_error("missing camera " + camera);
  if (width > m->vis.global.offwidth || height > m->vis.global.offheight) {
    throw std::runtime_error("camera resolution exceeds the model's offscreen buffer");
  }
  makeEglContextCurrent();
  mjv_defaultScene(&scene_);
  mjv_defaultOption(&option_);
  mjv_defaultCamera(&camera_);
  mjr_defaultContext(&context_);
  mjv_makeScene(m, &scene_, 2000);
  mjr_makeContext(m, &context_, mjFONTSCALE_100);
  mjr_setBuffer(mjFB_OFFSCREEN, &context_);
  camera_.type = mjCAMERA_FIXED;
  camera_.fixedcamid = cam_id_;
  // A depth camera does not see the debug geoms (sites, collision hulls).
  for (int g = 0; g < mjNGROUP; ++g) option_.geomgroup[g] = g <= 2;
  option_.sitegroup[0] = option_.sitegroup[1] = option_.sitegroup[2] = 0;
  scene_.flags[mjRND_SHADOW] = 0;
}

RgbdCamera::~RgbdCamera() {
  mjr_freeContext(&context_);
  mjv_freeScene(&scene_);
}

RgbdFrame RgbdCamera::capture(const mjModel* m, mjData* d) {
  mjv_updateScene(m, d, &option_, nullptr, &camera_, mjCAT_ALL, &scene_);
  const mjrRect viewport = {0, 0, width_, height_};
  mjr_render(viewport, &scene_, &context_);

  RgbdFrame f;
  f.width = width_;
  f.height = height_;
  std::vector<uint8_t> rgb(3 * width_ * height_);
  std::vector<float> depth(width_ * height_);
  mjr_readPixels(rgb.data(), depth.data(), viewport, &context_);

  // OpenGL rows are bottom-up; depth is the nonlinear buffer value.
  const double extent = m->stat.extent;
  const double znear = m->vis.map.znear * extent, zfar = m->vis.map.zfar * extent;
  f.rgb.resize(rgb.size());
  f.depth.resize(depth.size());
  for (int r = 0; r < height_; ++r) {
    const int src = height_ - 1 - r;
    std::copy_n(rgb.data() + 3 * src * width_, 3 * width_, f.rgb.data() + 3 * r * width_);
    for (int c = 0; c < width_; ++c) {
      const double z = depth[src * width_ + c];
      f.depth[r * width_ + c] =
          z >= 1.0 ? 0.0f : static_cast<float>(znear / (1.0 - z * (1.0 - znear / zfar)));
    }
  }
  f.world_T_camera = poseFrom(d->cam_xpos + 3 * cam_id_, d->cam_xmat + 9 * cam_id_);
  f.focal_px = 0.5 * height_ / std::tan(0.5 * m->cam_fovy[cam_id_] * M_PI / 180.0);
  return f;
}

}  // namespace urbt::sim
