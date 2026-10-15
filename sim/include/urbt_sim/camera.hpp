// Offscreen RGB-D rendering of a MuJoCo camera through headless EGL
// (Mesa llvmpipe on CPU nodes, the NVIDIA driver on GPU nodes).
#pragma once

#include <mujoco/mujoco.h>

#include <Eigen/Geometry>

#include <cstdint>
#include <string>
#include <vector>

namespace urbt::sim {

struct RgbdFrame {
  int width = 0, height = 0;
  std::vector<uint8_t> rgb;  // row-major, row 0 = top of the image
  std::vector<float> depth;  // meters along the optical axis, 0 = no return
  Eigen::Isometry3d world_T_camera = Eigen::Isometry3d::Identity();  // MuJoCo camera frame
  double focal_px = 0.0;  // square pixels
};

class RgbdCamera {
 public:
  RgbdCamera(const mjModel* m, const std::string& camera, int width, int height);
  ~RgbdCamera();
  RgbdCamera(const RgbdCamera&) = delete;
  RgbdCamera& operator=(const RgbdCamera&) = delete;

  RgbdFrame capture(const mjModel* m, mjData* d);

 private:
  int cam_id_ = -1;
  int width_, height_;
  mjvScene scene_;
  mjvOption option_;
  mjvCamera camera_;
  mjrContext context_;
};

}  // namespace urbt::sim
