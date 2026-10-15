// Runs the pick-and-place trees against the MuJoCo UR16e.
//
//   urbt_sim run   --tree recovery --seed 7 [--record runs/seed7]
//   urbt_sim batch --seeds 0:200 --out runs/ab.csv [--trees recovery,baseline]
//
// `run --record` writes everything tools/render_demo.py needs for a video:
// joint states at 30 fps, tree transitions, wrist-camera frames, robot log.

#include "urbt/trial.hpp"
#include "urbt_sim/scenario.hpp"
#include "urbt_sim/sim_robot.hpp"

#include <chrono>
#include <cstdio>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>

namespace fs = std::filesystem;
using namespace urbt;
using namespace urbt::sim;

namespace {

constexpr double kTick = 0.02;  // the tree ticks at 50 Hz of sim time
const Eigen::Vector3d kPlaceTarget(0.45, -0.40, 0.0);

std::string treeFile(const std::string& name) {
  if (name == "recovery" || name == "baseline") {
    return std::string(URBT_TREES_DIR) + "/pick_place_" + name + ".xml";
  }
  return name;
}

struct Outcome {
  TrialResult trial;
  bool placed = false;
  double sim_time = 0.0;
  double wall_time = 0.0;
};

class Recorder {
 public:
  explicit Recorder(const fs::path& dir) : dir_(dir) {
    fs::create_directories(dir / "camera");
    frames_.open(dir / "frames.bin", std::ios::binary);
    log_.open(dir / "robot_log.txt");
    det_.open(dir / "detections.jsonl");
  }

  void frame(const World& w) {
    const mjModel* m = w.model();
    const mjData* d = w.data();
    std::vector<float> row;
    row.push_back(static_cast<float>(d->time));
    for (int i = 0; i < m->nq; ++i) row.push_back(static_cast<float>(d->qpos[i]));
    for (int i = 0; i < 3 * m->nmocap; ++i) row.push_back(static_cast<float>(d->mocap_pos[i]));
    for (int i = 0; i < 4 * m->nmocap; ++i) row.push_back(static_cast<float>(d->mocap_quat[i]));
    frames_.write(reinterpret_cast<const char*>(row.data()), row.size() * sizeof(float));
    ++frame_count_;
  }

  void detection(const DetectionDebug& dbg) {
    char name[64];
    std::snprintf(name, sizeof(name), "camera/det_%03d.ppm", det_count_++);
    std::ofstream img(dir_ / name, std::ios::binary);
    const RgbdFrame& f = dbg.frame;
    img << "P6\n" << f.width << " " << f.height << "\n255\n";
    img.write(reinterpret_cast<const char*>(f.rgb.data()), f.rgb.size());
    // Bounding box of the pixels the detector used, for the video overlay.
    int u0 = f.width, v0 = f.height, u1 = -1, v1 = -1, n = 0;
    for (int v = 0; v < f.height; ++v) {
      for (int u = 0; u < f.width; ++u) {
        if (!dbg.mask[v * f.width + u]) continue;
        u0 = std::min(u0, u), u1 = std::max(u1, u), v0 = std::min(v0, v), v1 = std::max(v1, v), ++n;
      }
    }
    det_ << "{\"t\": " << dbg.time << ", \"file\": \"" << name << "\", \"found\": "
         << (dbg.result ? "true" : "false") << ", \"pixels\": " << n << ", \"box\": [" << u0
         << ", " << v0 << ", " << u1 << ", " << v1 << "], \"size\": [" << f.width << ", "
         << f.height << "]}\n";
  }

  void log(double t, const std::string& msg) { log_ << "[" << t << "] " << msg << "\n"; }

  void finish(const World& w) {
    std::ofstream meta(dir_ / "frames_meta.json");
    meta << "{\"nq\": " << w.model()->nq << ", \"nmocap\": " << w.model()->nmocap
         << ", \"frames\": " << frame_count_ << ", \"fps\": " << 1.0 / w.frame_period << "}\n";
  }

 private:
  fs::path dir_;
  std::ofstream frames_, log_, det_;
  int frame_count_ = 0;
  int det_count_ = 0;
};

Outcome runOne(World& world, const std::string& tree, uint32_t seed, const std::string& record,
               bool verbose) {
  const auto t0 = std::chrono::steady_clock::now();
  const Scenario sc = sampleScenario(seed);
  SimRobotOptions opt;
  applyScenario(world, sc, opt.home);
  SimRobot robot(world, opt, seed);
  robot.setCameraCalibrationError(sc.camera_error);

  std::unique_ptr<Recorder> rec;
  if (!record.empty()) {
    rec = std::make_unique<Recorder>(record);
    std::ofstream(fs::path(record) / "scenario.json") << sc.json() << "\n";
    world.on_frame = [&] { rec->frame(world); };
    robot.on_detection = [&](const DetectionDebug& dbg) { rec->detection(dbg); };
  }
  robot.on_log = [&](const std::string& msg) {
    if (rec) rec->log(world.time(), msg);
    if (verbose) std::printf("  [%6.2f] %s\n", world.time(), msg.c_str());
  };

  TrialConfig cfg;
  cfg.tree_file = treeFile(tree);
  cfg.place_target = kPlaceTarget;
  cfg.max_ticks = static_cast<int>(150.0 / kTick);
  cfg.after_tick = [&] { world.step(kTick); };
  if (rec) {
    cfg.make_loggers = [&](BT::Tree& t) {
      std::vector<std::unique_ptr<BT::StatusChangeLogger>> v;
      v.push_back(std::make_unique<JsonlTransitionLogger>(
          t, (fs::path(record) / "bt.jsonl").string(), [&] { return world.time(); }));
      return v;
    };
  }

  Outcome out;
  out.trial = runTrial(robot.robot(), cfg);
  world.step(rec ? 1.0 : 0.5);  // let the scene come to rest (and give the video a tail)
  out.placed = objectPlaced(world, sc, kPlaceTarget);
  out.sim_time = world.time();
  out.wall_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  world.on_frame = nullptr;

  if (rec) {
    rec->finish(world);
    std::ofstream(fs::path(record) / "result.json")
        << "{\"tree\": \"" << tree << "\", \"status\": \"" << BT::toStr(out.trial.status)
        << "\", \"placed\": " << (out.placed ? "true" : "false")
        << ", \"safe_stop\": " << (out.trial.log.safe_stopped ? "true" : "false")
        << ", \"outcomes\": \"" << out.trial.outcomes << "\"}\n";
  }
  return out;
}

std::string failureSummary(const TrialLog& log) {
  std::string s;
  for (const auto& f : log.failures) {
    if (!s.empty()) s += " ";
    s += f.node.substr(f.node.rfind('/') + 1) + ":" + std::string(toString(f.code));
  }
  return s;
}

int usage() {
  std::cerr << "usage:\n"
               "  urbt_sim run   --tree recovery|baseline|FILE --seed N [--record DIR]\n"
               "  urbt_sim batch --seeds A:B --out FILE.csv [--trees recovery,baseline]\n";
  return 2;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) return usage();
  const std::string mode = argv[1];
  std::string tree = "recovery", record, out = "runs/ab.csv", trees = "recovery,baseline";
  uint32_t seed = 0, seed_from = 0, seed_to = 50;
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    const bool v = i + 1 < argc;
    if (a == "--tree" && v) tree = argv[++i];
    else if (a == "--seed" && v) seed = static_cast<uint32_t>(std::stoul(argv[++i]));
    else if (a == "--record" && v) record = argv[++i];
    else if (a == "--out" && v) out = argv[++i];
    else if (a == "--trees" && v) trees = argv[++i];
    else if (a == "--seeds" && v) {
      const std::string r = argv[++i];
      const auto c = r.find(':');
      seed_from = static_cast<uint32_t>(std::stoul(r.substr(0, c)));
      seed_to = static_cast<uint32_t>(std::stoul(r.substr(c + 1)));
    } else {
      return usage();
    }
  }

  World world(std::string(URBT_MODELS_DIR) + "/scene.xml");

  if (mode == "run") {
    std::printf("seed %u (%s), tree %s\n", seed, sampleScenario(seed).tags().c_str(), tree.c_str());
    const Outcome o = runOne(world, tree, seed, record, true);
    std::printf("result: %s, object placed: %s, safe stop: %s, sim %.1f s, wall %.1f s\n",
                BT::toStr(o.trial.status).c_str(), o.placed ? "yes" : "no",
                o.trial.log.safe_stopped ? "yes" : "no", o.sim_time, o.wall_time);
    std::printf("failures: %s\noutcomes: %s\n", failureSummary(o.trial.log).c_str(),
                o.trial.outcomes.c_str());
    return o.placed ? 0 : 1;
  }

  if (mode == "batch") {
    fs::create_directories(fs::path(out).parent_path().empty() ? "." : fs::path(out).parent_path());
    std::ofstream csv(out);
    csv << "seed,tree,scenario,status,placed,safe_stop,attempts,sim_time,wall_time,failures,outcomes\n";
    std::vector<std::string> names;
    std::stringstream ss(trees);
    for (std::string t; std::getline(ss, t, ',');) names.push_back(t);
    for (uint32_t s = seed_from; s < seed_to; ++s) {
      for (const auto& t : names) {
        const Outcome o = runOne(world, t, s, "", false);
        const size_t attempts = o.trial.log.grasps_tried.size();
        csv << s << "," << t << "," << sampleScenario(s).tags() << "," << BT::toStr(o.trial.status)
            << "," << o.placed << "," << o.trial.log.safe_stopped << "," << attempts << ","
            << o.sim_time << "," << o.wall_time << ",\"" << failureSummary(o.trial.log) << "\",\""
            << o.trial.outcomes << "\"\n";
        csv.flush();
        std::printf("seed %3u %-9s %-15s %-8s placed=%d  %.1fs sim  %.1fs wall  %s\n", s, t.c_str(),
                    sampleScenario(s).tags().c_str(), BT::toStr(o.trial.status).c_str(), o.placed,
                    o.sim_time, o.wall_time, failureSummary(o.trial.log).c_str());
        std::fflush(stdout);
      }
    }
    return 0;
  }
  return usage();
}
