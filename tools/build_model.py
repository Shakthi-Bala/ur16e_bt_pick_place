#!/usr/bin/env python3
"""Build the MuJoCo model of a UR16e + Robotiq 2F-85 + wrist RGB-D camera.

Sources, both fetched from upstream so the model can be regenerated:
  * UR16e kinematics, inertias and meshes: ros-humble-ur-description (xacro -> URDF)
  * Robotiq 2F-85: google-deepmind/mujoco_menagerie (BSD-2-Clause)

The UR visual meshes are .dae, which MuJoCo cannot read; each one is split by
material into .obj parts so the arm keeps its real grey/black/blue colors.

  python3 tools/build_model.py --menagerie /path/to/mujoco_menagerie
writes models/ur16e_2f85.xml and models/assets/{ur16e,robotiq_2f85}/.
"""

import argparse
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

import mujoco
import numpy as np
import trimesh  # + fast_simplification for decimation
import yaml
from lxml import etree

REPO = Path(__file__).resolve().parent.parent
MODELS = REPO / "models"

ARM_JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
              "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
# Position-servo gains per joint (kp, kd). Large joints need more stiffness.
SERVO_GAINS = [(6000, 600), (6000, 600), (4000, 400), (800, 60), (800, 60), (500, 40)]
JOINT_DAMPING = [10, 10, 8, 2, 2, 2]
DECIMATE = 0.0  # fraction of faces to remove from dense visual meshes (decimation opens holes in the UR caps)


def ur_description() -> Path:
  prefix = os.environ.get("CONDA_PREFIX") or "/opt/ros/humble"
  path = Path(prefix) / "share" / "ur_description"
  if not path.is_dir():
    raise SystemExit(f"ur_description not found under {prefix}; source ROS 2 Humble first")
  return path


def convert_visual(dae: Path, out_dir: Path, stem: str) -> list[tuple[str, tuple]]:
  """Splits a .dae into one .obj per material color. Returns [(file, rgba)]."""
  scene = trimesh.load(dae, force="scene")
  by_color: dict[tuple, list] = {}
  for node in scene.graph.nodes_geometry:
    transform, geom_name = scene.graph[node]
    mesh = scene.geometry[geom_name].copy()
    mesh.apply_transform(transform)
    color = (0.7, 0.7, 0.7, 1.0)
    material = getattr(mesh.visual, "material", None)
    if material is not None and getattr(material, "main_color", None) is not None:
      color = tuple(np.round(np.asarray(material.main_color) / 255.0, 3))
    by_color.setdefault(color, []).append(mesh)
  parts = []
  for i, (color, meshes) in enumerate(sorted(by_color.items())):
    merged = trimesh.util.concatenate(meshes)
    # The CAD meshes are far denser than a 640x480 render needs; keep the repo small.
    if DECIMATE > 0 and len(merged.faces) > 2000:
      merged = merged.simplify_quadric_decimation(percent=DECIMATE)
    name = f"{stem}_{i}.obj"
    # Plain geometry only; colors go on the MuJoCo geoms.
    merged.visual = trimesh.visual.ColorVisuals()
    merged.export(out_dir / name, digits=5)
    parts.append((name, color))
  return parts


def make_urdf(work: Path, asset_dir: Path) -> Path:
  urdf_raw = work / "ur16e_raw.urdf"
  xacro = shutil.which("xacro")
  if xacro is None:
    raise SystemExit("xacro not found; source ROS 2 Humble first")
  subprocess.run([xacro, str(ur_description() / "urdf" / "ur.urdf.xacro"),
                  "ur_type:=ur16e", "name:=ur16e"], check=True, stdout=open(urdf_raw, "w"))

  tree = etree.parse(str(urdf_raw))
  root = tree.getroot()
  for link in root.findall("link"):
    for visual in link.findall("visual"):
      mesh = visual.find("geometry/mesh")
      if mesh is None:
        continue
      rel = mesh.get("filename").split("ur_description/")[-1]
      parts = convert_visual(ur_description() / rel, asset_dir, f"{link.get('name')}_vis")
      origin = visual.find("origin")
      for name, rgba in parts:
        v = etree.SubElement(link, "visual")
        if origin is not None:
          v.append(etree.fromstring(etree.tostring(origin)))
        g = etree.SubElement(etree.SubElement(v, "geometry"), "mesh")
        g.set("filename", name)
        m = etree.SubElement(v, "material", name=f"c{abs(hash(rgba)) % 10**8}")
        etree.SubElement(m, "color", rgba=" ".join(str(c) for c in rgba))
      link.remove(visual)
    for collision in link.findall("collision"):
      mesh = collision.find("geometry/mesh")
      rel = mesh.get("filename").split("ur_description/")[-1]
      name = f"{link.get('name')}_col.stl"
      shutil.copy(ur_description() / rel, asset_dir / name)
      mesh.set("filename", name)

  # Tell MuJoCo's URDF importer to keep visuals and static frames (tool0, flange).
  mj = etree.SubElement(root, "mujoco")
  etree.SubElement(mj, "compiler", meshdir=str(asset_dir), discardvisual="false",
                   fusestatic="false", strippath="false", balanceinertia="true")
  out = work / "ur16e.urdf"
  tree.write(str(out), pretty_print=True)
  return out


def build(menagerie: Path) -> None:
  ur_assets = MODELS / "assets" / "ur16e"
  rq_assets = MODELS / "assets" / "robotiq_2f85"
  for d in (ur_assets, rq_assets):
    shutil.rmtree(d, ignore_errors=True)
    d.mkdir(parents=True)

  # ur_description writes some limits as "!degrees 180".
  yaml.SafeLoader.add_constructor(
      "!degrees", lambda loader, node: np.radians(float(loader.construct_scalar(node))))
  limits = yaml.safe_load(open(ur_description() / "config" / "ur16e" / "joint_limits.yaml"))
  limits = limits["joint_limits"]

  with tempfile.TemporaryDirectory() as tmp:
    urdf = make_urdf(Path(tmp), ur_assets)
    spec = mujoco.MjSpec.from_file(str(urdf))

  spec.modelname = "ur16e_2f85"
  spec.compiler.degree = False
  spec.meshdir = "assets"
  for mesh in spec.meshes:
    mesh.file = "ur16e/" + Path(mesh.file).name

  for geom in spec.geoms:
    if geom.meshname.endswith("_col"):
      geom.group = 3
      geom.rgba = [0.5, 0.5, 0.5, 0]
    else:
      geom.contype = 0
      geom.conaffinity = 0
      geom.group = 2

  for i, name in enumerate(ARM_JOINTS):
    joint = spec.joint(name)
    joint.armature = 0.1
    joint.damping = [JOINT_DAMPING[i], 0, 0]  # [linear, quadratic, cubic]
    lim = limits[name]
    joint.range = [lim["min_position"], lim["max_position"]]
    kp, kd = SERVO_GAINS[i]
    act = spec.add_actuator(name=name.replace("_joint", ""), target=name)
    act.trntype = mujoco.mjtTrn.mjTRN_JOINT
    act.gaintype = mujoco.mjtGain.mjGAIN_FIXED
    act.biastype = mujoco.mjtBias.mjBIAS_AFFINE
    act.gainprm[0] = kp
    act.biasprm[:3] = [0, -kp, -kd]
    act.ctrlrange = joint.range
    act.forcerange = [-lim["max_effort"], lim["max_effort"]]

  # base_link_inertia and shoulder_link are siblings in the URDF (both children
  # of base_link), so MuJoCo does not filter them like a parent/child pair, and
  # their collision meshes overlap by 0.3 mm in every configuration. This is the
  # pair MoveIt's setup assistant would mark "adjacent" in the SRDF.
  spec.add_exclude(bodyname1="base_link_inertia", bodyname2="shoulder_link")

  # Gravity compensation in the arm, as the real controller does it.
  for body in spec.bodies:
    if body.name not in ("world",):
      body.gravcomp = 1.0

  # --- gripper ---------------------------------------------------------------
  src = menagerie / "robotiq_2f85"
  for stl in (src / "assets").glob("*.stl"):
    shutil.copy(stl, rq_assets / stl.name)
  shutil.copy(src / "LICENSE", rq_assets / "LICENSE")
  gripper = mujoco.MjSpec.from_file(str(src / "2f85.xml"))
  # Menagerie limits the finger tendon to 5 N, which drops 5 cm boxes on lift
  # (the pads rock on the passive linkage). The real 2F-85 grips with 20-235 N.
  gripper.actuator("fingers_actuator").forcerange = [-20, 20]
  gripper.meshdir = ""
  for mesh in gripper.meshes:
    mesh.file = "robotiq_2f85/" + Path(mesh.file).name
  for body in gripper.bodies:
    body.gravcomp = 1.0

  tool0 = spec.body("tool0")
  mount = tool0.add_frame()
  mount.attach_body(gripper.body("base_mount"), "rq_", "")

  # TCP between the finger pads. +z approach, +y finger closing direction.
  base = spec.body("rq_base")
  base.add_site(name="tcp", pos=[0, 0, 0.145], size=[0.006, 0, 0], rgba=[1, 0.3, 0.1, 0.8],
                group=4)

  # Wrist RGB-D camera (RealSense D435-sized), offset from the tool axis and
  # looking along it. MuJoCo cameras look down their own -z.
  cam_body = tool0.add_body(name="wrist_camera_mount", pos=[0, -0.085, 0.035])
  cam_body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.045, 0.0125, 0.013],
                    rgba=[0.12, 0.12, 0.13, 1], contype=0, conaffinity=0, group=2)
  cam_body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.046, 0.016, 0.016],
                    rgba=[0, 0, 0, 0], group=3)
  cam_body.add_camera(name="wrist_rgbd", pos=[0, 0, 0.014], quat=[0, 1, 0, 0], fovy=58)
  cam_body.gravcomp = 1.0

  spec.meshdir = str(MODELS / "assets")
  for mesh in spec.meshes:
    if not mesh.file.startswith("/"):
      mesh.file = str(MODELS / "assets" / mesh.file)
  model = spec.compile()  # fail here, not at load time
  # to_xml() needs resolvable paths, so write absolute ones and relativize the text.
  xml = spec.to_xml().replace(str(MODELS / "assets") + "/", "")
  xml = xml.replace(f'meshdir="{MODELS / "assets"}"', 'meshdir="assets"')
  out = MODELS / "ur16e_2f85.xml"
  out.write_text(xml)
  print(f"wrote {out}: nbody={model.nbody} njnt={model.njnt} nu={model.nu} ngeom={model.ngeom}")


if __name__ == "__main__":
  ap = argparse.ArgumentParser()
  ap.add_argument("--menagerie", required=True, type=Path)
  ap.add_argument("--decimate", type=float, default=DECIMATE)
  args = ap.parse_args()
  DECIMATE = args.decimate
  build(args.menagerie)
