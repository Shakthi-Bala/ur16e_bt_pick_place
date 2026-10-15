#!/usr/bin/env python3
"""Render a recorded trial (urbt_sim run --record DIR) as a demo video.

Left: the cell, with the wrist camera's last frame inset (object pixels the
detector used are tinted green). Right: the behavior tree, nodes lit by their
live status. Bottom: the robot's latest log line.

  python3 tools/render_demo.py runs/seed1003 --out docs/media/occluded.mp4 \
      [--gif docs/media/occluded.gif] [--speed 2] [--title "..."]

Needs MUJOCO_GL=egl (or osmesa) for headless rendering, and ffmpeg (pip install imageio-ffmpeg).
"""

import argparse
import json
import subprocess
from pathlib import Path

import matplotlib
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

REPO = Path(__file__).resolve().parent.parent


def ffmpeg_exe() -> str:
  # imageio-ffmpeg ships a recent static build; conda's ROS env can pin an old one.
  try:
    import imageio_ffmpeg
    return imageio_ffmpeg.get_ffmpeg_exe()
  except ImportError:
    return "ffmpeg"
FONT_DIR = Path(matplotlib.get_data_path()) / "fonts" / "ttf"

W, H = 1280, 720
SCENE_W = 800
BG = (252, 252, 251)
PANEL = (245, 245, 242)
INK, INK_2, INK_3 = (11, 11, 11), (82, 81, 78), (150, 149, 144)
LINE = (214, 213, 208)
STATUS = {
    "RUNNING": (237, 161, 0),   # amber
    "SUCCESS": (27, 155, 98),   # green
    "FAILURE": (219, 64, 64),   # red
}
FLASH = 1.2  # seconds a finished node keeps its color

# Nodes that only add noise to the picture.
HIDDEN_KINDS = {"ForceSuccess"}


def font(size, bold=False):
  return ImageFont.truetype(str(FONT_DIR / ("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf")), size)


class TreeView:
  """Indented outline of the tree, colored by status at a given time."""

  def __init__(self, path: Path):
    self.nodes, self.events = {}, []
    for line in path.read_text().splitlines():
      e = json.loads(line)
      if "node" in e:
        self.nodes[e["node"]] = e
      else:
        self.events.append(e)
    child_ids = {c for n in self.nodes.values() for c in n["children"]}
    root = next(u for u in self.nodes if u not in child_ids)
    self.rows = []  # (uid, depth)
    self._walk(root, 0)
    self.times = np.array([e["t"] for e in self.events])

  def _walk(self, uid, depth, parent_label=None):
    n = self.nodes[uid]
    # Skip wrappers and the "Pick" sequence directly under the "Pick" subtree.
    if n["kind"] in HIDDEN_KINDS or (parent_label and self.label(uid)[0] == parent_label
                                      and len(n["children"]) > 0):
      for c in n["children"]:
        self._walk(c, depth, parent_label)
      return
    self.rows.append((uid, depth))
    for c in n["children"]:
      self._walk(c, depth + 1, self.label(uid)[0])

  def label(self, uid):
    n = self.nodes[uid]
    kind, name = n["kind"], n["name"]
    if kind == "SubTree":
      return name or "SubTree", True
    if name and name != kind:
      return f"{name}", False
    return kind, False

  def status_at(self, t):
    """uid -> (status, age) for nodes that are running or finished recently."""
    out = {}
    k = np.searchsorted(self.times, t, side="right")
    for e in self.events[:k]:
      if e["to"] == "IDLE":
        continue
      out[e["uid"]] = (e["to"], t - e["t"])
    return {u: s for u, s in out.items() if s[0] == "RUNNING" or s[1] < FLASH}

  def active_leaf(self, t):
    st = self.status_at(t)
    running = [u for u, (s, _) in st.items() if s == "RUNNING" and not self.nodes[u]["children"]]
    return self.label(running[-1])[0] if running else None


def draw_tree(img, view: TreeView, t):
  d = ImageDraw.Draw(img)
  x0 = SCENE_W
  d.rectangle([x0, 0, W, H], fill=PANEL)
  d.line([x0, 0, x0, H], fill=LINE, width=1)
  d.text((x0 + 22, 18), "Behavior tree", font=font(17, True), fill=INK)
  lx = x0 + 22
  for s, word in [("RUNNING", "running"), ("SUCCESS", "success"), ("FAILURE", "failure")]:
    d.ellipse([lx, 47, lx + 8, 55], fill=STATUS[s])
    d.text((lx + 13, 42), word, font=font(12), fill=INK_2)
    lx += 13 + d.textlength(word, font=font(12)) + 18
  status = view.status_at(t)
  top, avail = 74, H - 74 - 64
  row_h = min(16, avail / max(1, len(view.rows)))
  fs = font(int(max(10, min(12.5, row_h - 2.5))))
  fb = font(int(max(10, min(12.5, row_h - 2.5))), True)
  for i, (uid, depth) in enumerate(view.rows):
    y = top + i * row_h
    x = x0 + 22 + depth * 14
    text, is_header = view.label(uid)
    st = status.get(uid)
    if st:
      col = STATUS[st[0]]
      fade = 1.0 if st[0] == "RUNNING" else max(0.25, 1 - st[1] / FLASH)
      bg = tuple(int(c * 0.22 * fade + p * (1 - 0.22 * fade)) for c, p in zip(col, PANEL))
      w = d.textlength(text, font=fb if is_header else fs)
      d.rounded_rectangle([x - 5, y, x + w + 16, y + row_h - 1.5], radius=4, fill=bg)
      d.ellipse([x + w + 6, y + row_h / 2 - 3, x + w + 12, y + row_h / 2 + 3], fill=col)
    d.text((x, y + 1), text, font=fb if is_header else fs,
           fill=INK if (st or is_header) else INK_2)


def wrap(text, width=96):
  return text if len(text) <= width else text[: width - 1] + "…"


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("run", type=Path)
  ap.add_argument("--out", type=Path, required=True)
  ap.add_argument("--gif", type=Path)
  ap.add_argument("--speed", type=float, default=2.0)
  ap.add_argument("--fps", type=int, default=30)
  ap.add_argument("--title", default="")
  ap.add_argument("--azimuth", type=float, default=150)
  ap.add_argument("--elevation", type=float, default=-30)
  a = ap.parse_args()
  run = a.run

  m = mujoco.MjModel.from_xml_path(str(REPO / "models" / "scene.xml"))
  dd = mujoco.MjData(m)
  sc = json.loads((run / "scenario.json").read_text())
  g = m.geom("target_geom").id
  m.geom_size[g] = sc["target_half"]
  m.geom_rbound[g] = float(np.linalg.norm(sc["target_half"]))
  meta = json.loads((run / "frames_meta.json").read_text())
  nq, nm = meta["nq"], meta["nmocap"]
  frames = np.fromfile(run / "frames.bin", dtype=np.float32).reshape(-1, 1 + nq + 7 * nm)
  result = json.loads((run / "result.json").read_text())
  view = TreeView(run / "bt.jsonl")
  dets = [json.loads(l) for l in (run / "detections.jsonl").read_text().splitlines()]
  logs = []
  for line in (run / "robot_log.txt").read_text().splitlines():
    tt, msg = line[1:].split("] ", 1)
    logs.append((float(tt), msg))

  renderer = mujoco.Renderer(m, H, SCENE_W)
  cam = mujoco.MjvCamera()
  cam.lookat[:] = [0.40, -0.10, 0.14]
  cam.azimuth, cam.elevation, cam.distance = a.azimuth, a.elevation, 1.68

  t_end = float(frames[-1, 0])
  n_out = int(t_end / a.speed * a.fps)
  a.out.parent.mkdir(parents=True, exist_ok=True)
  ff = subprocess.Popen(
      [ffmpeg_exe(), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
       "-r", str(a.fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23",
       "-preset", "slow", "-movflags", "+faststart", str(a.out)], stdin=subprocess.PIPE)

  title = a.title or f"UR16e pick-and-place · {result['tree']} tree · scene {sc['seed']} ({sc['tags']})"
  f_title, f_small, f_cap = font(17, True), font(12), font(13)
  for i in range(n_out):
    t = i * a.speed / a.fps
    row = frames[min(len(frames) - 1, np.searchsorted(frames[:, 0], t))]
    dd.qpos[:] = row[1:1 + nq]
    dd.mocap_pos[:] = row[1 + nq:1 + nq + 3 * nm].reshape(nm, 3)
    dd.mocap_quat[:] = row[1 + nq + 3 * nm:].reshape(nm, 4)
    mujoco.mj_forward(m, dd)
    renderer.update_scene(dd, camera=cam)
    img = Image.new("RGB", (W, H), BG)
    img.paste(Image.fromarray(renderer.render()), (0, 0))
    draw_tree(img, view, t)
    d = ImageDraw.Draw(img)

    # title + time
    d.rounded_rectangle([14, 12, 14 + d.textlength(title, font=f_title) + 24, 46], radius=8,
                        fill=(255, 255, 255))
    d.text((26, 18), title, font=f_title, fill=INK)
    d.text((26, 54), f"t = {t:5.1f} s   ({a.speed:g}× speed)", font=f_small, fill=INK_2)

    # wrist camera inset: last detection so far
    seen = [e for e in dets if e["t"] <= t]
    if seen:
      e = seen[-1]
      inset = Image.open(run / e["file"]).convert("RGB")
      if e.get("pixels", 0) > 0:
        u0, v0, u1, v1 = e["box"]
        di = ImageDraw.Draw(inset)
        col = STATUS["SUCCESS"] if e["found"] else STATUS["RUNNING"]
        di.rectangle([u0 - 3, v0 - 3, u1 + 3, v1 + 3], outline=col, width=2)
        di.text((u0 - 3, max(0, v0 - 15)), "red_box", font=font(11, True), fill=col)
      inset = inset.resize((240, 180))
      x, y = SCENE_W - 240 - 18, 92
      d.rounded_rectangle([x - 4, y - 26, x + 244, y + 184], radius=8, fill=(255, 255, 255))
      img.paste(inset, (x, y))
      ok = "object found" if e["found"] else "object not visible"
      col = STATUS["SUCCESS"] if e["found"] else STATUS["FAILURE"]
      d.text((x + 2, y - 21), "wrist camera · ", font=f_small, fill=INK_2)
      d.text((x + 2 + d.textlength("wrist camera · ", font=f_small), y - 21), ok, font=f_small,
             fill=col)

    # caption: latest robot log line + active leaf
    msg = [mm for tt, mm in logs if tt <= t]
    leaf = view.active_leaf(t)
    cap = (f"▶ {leaf}   " if leaf else "") + (msg[-1] if msg else "")
    d.rectangle([0, H - 44, SCENE_W, H], fill=(255, 255, 255))
    d.line([0, H - 44, SCENE_W, H - 44], fill=LINE)
    d.text((16, H - 32), wrap(cap), font=f_cap, fill=INK)

    # final verdict
    if t > t_end - 1.2:
      ok = result["placed"]
      text = "object placed ✓" if ok else ("safe stop: task failed" if result["safe_stop"] else "not placed")
      col = STATUS["SUCCESS"] if ok else STATUS["FAILURE"]
      tw = d.textlength(text, font=font(22, True))
      d.rounded_rectangle([SCENE_W - tw - 50, 12, SCENE_W - 14, 52], radius=10, fill=col)
      d.text((SCENE_W - tw - 32, 18), text, font=font(22, True), fill=(255, 255, 255))
    ff.stdin.write(img.tobytes())
  ff.stdin.close()
  ff.wait()
  renderer.close()
  print(f"wrote {a.out} ({n_out} frames)")

  if a.gif:
    a.gif.parent.mkdir(parents=True, exist_ok=True)
    pal = a.gif.with_suffix(".palette.png")
    vf = "fps=12,scale=800:-1:flags=lanczos"
    subprocess.run([ffmpeg_exe(), "-y", "-loglevel", "error", "-i", str(a.out), "-vf",
                    f"{vf},palettegen=stats_mode=diff", str(pal)], check=True)
    subprocess.run([ffmpeg_exe(), "-y", "-loglevel", "error", "-i", str(a.out), "-i", str(pal),
                    "-lavfi", f"{vf} [x]; [x][1:v] paletteuse=dither=bayer:bayer_scale=4",
                    str(a.gif)], check=True)
    pal.unlink()
    print(f"wrote {a.gif} ({a.gif.stat().st_size / 1e6:.1f} MB)")


if __name__ == "__main__":
  main()
