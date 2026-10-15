# UR16e pick-and-place behavior tree

[![ci](https://github.com/Shakthi-Bala/ur16e_bt_pick_place/actions/workflows/ci.yml/badge.svg)](https://github.com/Shakthi-Bala/ur16e_bt_pick_place/actions/workflows/ci.yml)

A pick-and-place skill for a UR16e with a Robotiq 2F-85, written in C++ with
[BehaviorTree.CPP 4](https://www.behaviortree.dev/). The tree recovers from the
failures a real cell runs into (a box hidden from the camera, a grasp blocked by
a wall, a box slipping out of the fingers) and checks its own result with the
camera. It runs against a MuJoCo model of the arm built from the official UR
description. Every failure seen in simulation is replayed as a regression test
in CI.

![Recovery tree on a hidden box next to a wall](docs/media/recovery_occluded_wall.gif)

<sub>The box is hidden behind the grey panel and pinned against a wall (2× speed). The tree looks again from
above, rejects two grasps that would hit the wall and the panel, takes the third, and confirms the place with the
wrist camera. Right: the live tree. Inset: what the wrist camera saw, with the detector's box.
[mp4](docs/media/recovery_occluded_wall.mp4)</sub>

## Results

200 random scenes the code was never tuned on (seeds 1000–1199), each run with both trees:

| | Baseline tree | Recovery tree |
|---|---:|---:|
| Objects placed, all scenes | 73 / 200 (36%) | **170 / 200 (85%)** |
| Nominal scenes (no occluder, no wall) | 70 / 89 (79%) | **81 / 89 (91%)** |
| Box hidden from the home camera | 3 / 41 (7%) | **33 / 41 (80%)** |
| Wall next to the box | 0 / 52 (0%) | **45 / 52 (87%)** |
| Silent failures (tree says success, box not placed) | 0 | 0 |

Paired by scene, the recovery tree placed the box where the baseline did not in 97 scenes, and never the reverse
(exact McNemar p ≈ 1e-29). Both trees have the same checks; the baseline only lacks the recovery branches. Re-running
the batch gives identical numbers.

<img src="docs/results/ab_chart.png" width="720" alt="Objects placed by scenario, baseline vs recovery tree, with 95% Wilson intervals">

Full table with intervals: [docs/results/summary.md](docs/results/summary.md). Every trial: [docs/results/ab_trials.csv](docs/results/ab_trials.csv).

<table>
<tr>
<td width="50%"><img src="docs/media/baseline_occluded_wall.gif" alt="Baseline tree on the same scene"></td>
<td width="50%"><img src="docs/media/recovery_drop.gif" alt="Recovery tree finding a dropped box"></td>
</tr>
<tr>
<td><sub><b>Baseline, same scene.</b> The box is not visible from home, so it stops safely after 1.8 s.</sub></td>
<td><sub><b>Recovery, box slips out in transport.</b> The grasp check fails, the tree searches the pick area,
then the place zone, finds the box and re-picks it.</sub></td>
</tr>
</table>

## How the tree recovers

[`trees/pick_place_recovery.xml`](trees/pick_place_recovery.xml), condensed:

```
Fallback
├── Retry ×3
│   └── Fallback
│       ├── Sequence
│       │   ├── Pick
│       │   │   ├── FindObject: detect from home → from the scan pose → over the place zone
│       │   │   ├── PlanGrasps, GripperOpen
│       │   │   ├── Retry over grasp candidates: PopGrasp → ToPregrasp → Approach
│       │   │   └── GripperClose → Lift → VerifyGrasp
│       │   └── Place
│       │       └── ToPlaceAbove → VerifyGrasp → Lower → Release → Retreat → VerifyPlaced → Home
│       └── Reset (open, home), then fail so the Retry runs another attempt
└── SafeStop: open, home, report (each step best-effort)
```

The baseline ([`trees/pick_place_baseline.xml`](trees/pick_place_baseline.xml)) uses the same leaf nodes, wired as a
straight sequence into the same safe stop.

Leaf nodes are small on purpose. Each one is a single robot command or a single check, and all recovery logic lives in
the XML. Robot commands return a `Job` that the tree polls once per tick. Halting a branch cancels the motion, so the
tree never blocks on the arm and never leaves it moving.

## What the simulation caught

These came out of running the tree against the simulator and the property tests, not out of reading the code. Each
one is now a test.

1. **A grasp blocked by a wall was retried forever.** The tree moved to the next grasp candidate only when the
   pregrasp pose was unreachable. Next to a wall the pregrasp, 12 cm up, is fine. It is the straight-down approach
   that hits the wall. The approach now sits inside the candidate loop (test `BlockedApproachTriesNextCandidate`,
   failure log row F009).
2. **A dropped box was reported as success.** A box slid out of the fingers while being lowered, after the last grasp
   check. Both trees now finish with `VerifyPlaced`, which looks at the place zone with the wrist camera. Silent
   failures went to zero (F010).
3. **The safe stop could abort halfway.** A random-fault property test (2,000 scripts per tree) found that a gripper
   that failed to open ended the safe-stop sequence before the arm went home. The safe-stop steps are now
   best-effort (F007, F008).
4. **Replay had a hidden input.** Turning the 44 simulated failures into tests, 3 of them did not replay to the
   result they had in the simulator. The number of grasp candidates depends on the box size perception measured, and
   it was not being recorded. It is now its own recorded channel.

## Record and replay

`RecordingRobot` wraps any backend and records what each call returned:

```
detect=miss,hit;grasps=4;move_free=ok,ok;move_linear=noplan,ok,ok,ok;close=ok;holding=yes,yes;placed=yes
```

The scripted `FakeRobot` plays that string back. Because the tree is deterministic given those outcomes, the replay
makes exactly the same decisions as the original run, in milliseconds and without a simulator.
[`tools/log_failures.py`](tools/log_failures.py) appends every simulated trial that hit a failure to
[`test/failure_log.csv`](test/failure_log.csv), and CI replays all 54 rows on every push, with a Release build and an
ASan + UBSan build.

```
$ ./build/urbt_replay --quiet --outcomes "detect=miss,hit;move_linear=noplan"
...
failures:
  tick 0  Pick::5/DetectFromHome  not_detected
  tick 6  Pick::5/Approach  no_plan

result: SUCCESS after 25 ticks
```

## The simulator

```mermaid
flowchart LR
  XML["trees/*.xml"] --> BT["BehaviorTree.CPP<br/>leaf nodes"]
  BT --> I["Perception · MotionPlanner<br/>Gripper · GraspPlanner"]
  I --> Rec["RecordingRobot"] --> Sim["SimRobot (MuJoCo)"]
  I --> Fake["FakeRobot<br/>(tests, replay)"]
  Rec -. "outcome script" .-> Fake
```

- **Robot:** the UR16e is converted from `ur_description` (xacro → URDF → MuJoCo) with the real meshes, plus the
  MuJoCo Menagerie Robotiq 2F-85 and a wrist RGB-D camera. See [`tools/build_model.py`](tools/build_model.py).
- **Perception:** renders the wrist camera headless with EGL, segments the target by color, and back-projects the
  depth pixels to estimate the box pose and size from its top face. Depth noise and a small hand-eye calibration
  error are simulated, so partial views give biased poses.
- **Motion:** closed-form UR inverse kinematics (all 8 branches, tested against MuJoCo's forward kinematics and a
  brute-force solver). Free-space moves use RRT-Connect with 5 mm clearance; approach, lift and place are straight
  Cartesian lines. A joint trajectory follower executes them.
- **Scenes:** each seed sets box size, pose and friction, two distractor boxes, and with probability 0.35 each a
  panel that hides the box from the home camera and a wall too close for a finger to fit.

A trial takes about 1.2 s of wall time on one CPU core. The 400-trial A/B batch runs in about a minute as a SLURM
array ([`slurm/`](slurm)).

## Running it

Core library, tests and the replay tool need only ROS 2 Humble's BehaviorTree.CPP:

```bash
sudo apt install ros-humble-behaviortree-cpp libeigen3-dev libgtest-dev
source /opt/ros/humble/setup.bash
cmake -S . -B build && cmake --build build
ctest --test-dir build
./build/urbt_replay --outcomes "detect=miss,hit;holding=no,yes,yes"
```

The simulator also needs MuJoCo (the pip wheel ships the C library) and EGL:

```bash
sudo apt install libegl-dev
pip install mujoco imageio-ffmpeg
cmake -S . -B build -DURBT_BUILD_SIM=ON && cmake --build build
export MUJOCO_GL=egl EGL_PLATFORM=surfaceless       # headless (Mesa); drop on a desktop GPU

./build/sim/urbt_sim run --tree recovery --seed 3 --record runs/s3
python3 tools/render_demo.py runs/s3 --out runs/s3.mp4 --gif runs/s3.gif
./build/sim/urbt_sim batch --seeds 1000:1200 --out runs/ab.csv
python3 tools/ab_report.py runs/ab.csv --out runs/report
```

## Layout

```
include/urbt/, src/   interfaces, leaf nodes, record/replay, scripted fake robot
trees/                recovery and baseline trees (XML)
test/                 GoogleTest suite and failure_log.csv
sim/                  MuJoCo backend: kinematics, planner, camera, scenes, CLI
models/               generated UR16e + 2F-85 model and the scene
tools/                model builder, video renderer, A/B report, failure logger
slurm/                A/B batch on a cluster
```

## Limitations

- **Simulation only.** This has not run on a real UR16e. The scenario mix is my choice (35% occluded, 35% wall), so
  the all-scenes percentages depend on it. The nominal-scene numbers are the least sensitive to that choice.
- **Perception** is color segmentation standing in for a learned detector such as Grounding DINO. The geometry after
  that (depth, partial views, calibration error) is real.
- **Motion planning** is my own IK and RRT-Connect behind the `MotionPlanner` interface, not MoveIt 2. A MoveIt
  backend would plug into the same interface.
- **Grasps are top-down only.** 13 of the recovery tree's 30 failures are scenes where no top-down grasp can get down
  to the box past the wall or panel. 5 are empty grasps: the simulated gripper's pads rock on ~5 cm boxes. I raised
  the finger force to 20 N, within the real 2F-85's 20–235 N range, and added pad torsional friction, but did not
  tune further against the test scenes. 3 are the arm failing to plan back home from inside the clutter.
- The learned-policy (PPO) reach fallback from the original plan is not implemented. The grasp-candidate fallback
  covers the same "planner says no" case.

Next steps, in order: a MoveIt 2 backend, side grasps for boxes against walls, a ROS 2 node with a Groot2 live view,
and a hardware trial.

## Credits

UR16e model from [Universal Robots' ROS 2 description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description)
(BSD-3-Clause, license file in `models/assets/ur16e/`). Robotiq 2F-85 from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
(BSD-2-Clause, license file in `models/assets/robotiq_2f85/`).
