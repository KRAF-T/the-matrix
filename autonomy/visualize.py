"""Offline visualisation of an autonomous run (evaluation tooling, not runtime).

    python -m autonomy.visualize runs/matrix/stage_b_s0 --out docs/media/stage_b_success.mp4

Left: top-down arena with what the controller *believed* (estimated pose and
1-sigma circle, LiDAR obstacles, selected stone, drop target) in solid colours,
and a clearly separated DEBUG layer of simulator ground truth (true robot,
opponent and stones) in thin grey/magenta outlines.  Right: the onboard camera
as recorded, with the controller's ArUco detections overlaid; below, the FSM
state, timer, gripper feedback, estimator confidence and the debug-only pose
error.  Also writes a PNG contact sheet of key moments next to the video.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import sys
import unicodedata
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from sensor_foundations.recording import ReplaySensorSource  # noqa: E402

from .evaluation import load_jsonl  # noqa: E402
from .field import QUARRIES, YELLOW_CONSTRUCTION_ZONES, YELLOW_THRONE_ROOM, robot_footprint, stone_footprint  # noqa: E402
from .geometry import Pose2D  # noqa: E402

W, H = 1280, 720
SCALE = 200.0                    # px per metre
ARENA_ORIGIN = (20, 70)          # top-left pixel of the table
STATE_COLOURS = {"SAFE_STOP": (40, 40, 220), "RETURN": (200, 120, 40), "GRASP": (40, 170, 40), "LIFT": (40, 170, 40)}


def to_px(x, y):
    # Same orientation as the rules' plan (table.svg): u along -y, v along -x.
    return int(ARENA_ORIGIN[0] + (1.5 - y) * SCALE), int(ARENA_ORIGIN[1] + (1.0 - x) * SCALE)


def poly(img, pts, colour, thickness=1, fill=None):
    p = np.array([to_px(x, y) for x, y in pts], np.int32)
    if fill is not None:
        cv2.fillPoly(img, [p], fill)
    cv2.polylines(img, [p], True, colour, thickness, cv2.LINE_AA)


def text(img, s, org, colour=(230, 230, 230), scale=0.5, thickness=1):
    # Hershey fonts are ASCII only (gripper statuses are French: strip accents).
    s = unicodedata.normalize("NFKD", str(s)).encode("ascii", "ignore").decode()
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, scale, colour, thickness, cv2.LINE_AA)


class Timeline:
    def __init__(self, rows):
        self.rows = rows
        self.times = [r["t"] for r in rows]

    def at(self, t):
        if not self.rows:
            return None
        i = bisect.bisect_right(self.times, t) - 1
        return self.rows[max(i, 0)]


def draw_static(img):
    tl, br = to_px(1.0, 1.5), to_px(-1.0, -1.5)
    cv2.rectangle(img, tl, br, (70, 95, 70), -1)
    cv2.rectangle(img, tl, br, (200, 200, 200), 2)
    poly(img, YELLOW_THRONE_ROOM.polygon, (0, 200, 255), 2)
    for z in YELLOW_CONSTRUCTION_ZONES:
        poly(img, z.polygon, (0, 170, 220), 1)
    for q in QUARRIES:
        poly(img, stone_footprint(q.center[0], q.center[1], q.long_axis_yaw), (120, 120, 120), 1)


def render_frame(t, est, vis, lid, truth, events, camera_img, info, show_truth=True):
    img = np.full((H, W, 3), 28, np.uint8)
    draw_static(img)
    text(img, "Arena (solid = controller belief, thin magenta/grey = DEBUG ground truth)", (20, 40), (200, 200, 200), 0.5)
    if show_truth and truth:
        for s in truth["stones"]:
            if s["z"] > -0.5:
                poly(img, stone_footprint(s["x"], s["y"], s["long_axis_yaw"]), (150, 150, 150), 1)
        ox, oy, _ = truth["opponent"]
        cv2.circle(img, to_px(ox, oy), int(0.15 * SCALE), (200, 60, 200), 1, cv2.LINE_AA)
        poly(img, robot_footprint(Pose2D(*truth["robot"])), (220, 80, 220), 1)
    if lid:
        for c in lid.get("clusters", []):
            cv2.circle(img, to_px(c[0], c[1]), 2, (180, 180, 255), -1)
        for c in lid.get("confirmed", []):
            cv2.circle(img, to_px(c["x"], c["y"]), max(3, int((c["r"] + 0.15) * SCALE)), (60, 60, 255), 2, cv2.LINE_AA)
    if info.get("target"):
        tx, ty = info["target"]["center"][:2]
        poly(img, stone_footprint(tx, ty, info["target"]["long_axis_yaw"]), (60, 230, 60), 2)
    if est:
        pose = Pose2D(est["x"], est["y"], est["yaw"])
        poly(img, robot_footprint(pose), (255, 200, 60), 2)
        cx, cy = to_px(pose.x, pose.y)
        hx, hy = to_px(*pose.compose(0.25, 0.0))
        cv2.arrowedLine(img, (cx, cy), (hx, hy), (255, 200, 60), 2, cv2.LINE_AA, tipLength=0.25)
        cv2.circle(img, (cx, cy), max(2, int(est["sigma_xy"] * SCALE)), (255, 255, 255), 1, cv2.LINE_AA)
    # Camera panel.
    cam_x, cam_y = 630, 20
    if camera_img is not None:
        cam = cv2.cvtColor(camera_img, cv2.COLOR_GRAY2BGR) if camera_img.ndim == 2 else camera_img.copy()
        if vis:
            for a in vis.get("accepted", []):
                pts = np.array(a.get("corners") or [], np.int32)
                if len(pts) == 4:
                    colour = (0, 255, 0) if a["face"] == "side" else ((0, 200, 255) if a["face"] == "top" else (0, 0, 255))
                    cv2.polylines(cam, [pts], True, colour, 2, cv2.LINE_AA)
                    text(cam, f"L{a['level']} {a['face'][:4]}", tuple(pts[0] + [0, -4]), colour, 0.4)
            text(cam, f"ID13 detections {vis.get('detections', 0)}  accepted {len(vis.get('accepted', []))}  rejected {vis.get('rejected', 0)}",
                 (8, 352), (255, 255, 255), 0.45)
        img[cam_y:cam_y + cam.shape[0], cam_x:cam_x + cam.shape[1]] = cam[:360, :640]
    else:
        text(img, "no camera frame", (cam_x + 240, cam_y + 180))
    cv2.rectangle(img, (cam_x, cam_y), (cam_x + 640, cam_y + 360), (120, 120, 120), 1)
    # Status panel.
    px, py = 630, 410
    state = est.get("state", "?") if est else "?"
    text(img, f"t = {t:5.1f} s / 100 s", (px, py), (255, 255, 255), 0.8, 2)
    text(img, f"FSM {state}", (px + 300, py), STATE_COLOURS.get(state, (255, 255, 255)), 0.8, 2)
    if est:
        g = est.get("gripper") or {}
        text(img, f"gripper: h={g.get('h', 0):.3f} m  target={g.get('target', 0):.3f}  status='{g.get('status', '')}'  holding={g.get('holding')}",
             (px, py + 30))
        text(img, f"estimate: ({est['x']:+.3f}, {est['y']:+.3f}, {math.degrees(est['yaw']):+6.1f} deg)  "
                  f"sigma_xy={est['sigma_xy'] * 1000:.0f} mm  conf={est['confidence']}", (px, py + 55))
        flags = [f for f in ("slip",) if est.get(f)] + ([f"hold: {est['hold']}"] if est.get("hold") else [])
        text(img, "flags: " + (", ".join(flags) or "-"), (px, py + 80))
        cmd = est.get("cmd") or [0, 0, 0]
        text(img, f"command: vx={cmd[0]:+.2f} vy={cmd[1]:+.2f} wz={cmd[2]:+.2f}", (px, py + 105))
    if show_truth and truth and est:
        err = math.hypot(est["x"] - truth["robot"][0], est["y"] - truth["robot"][1])
        dyaw = math.degrees(math.atan2(math.sin(est["yaw"] - truth["robot"][2]), math.cos(est["yaw"] - truth["robot"][2])))
        text(img, f"DEBUG ONLY (not available to the controller): pose error {err * 1000:.0f} mm, {dyaw:+.2f} deg",
             (px, py + 135), (220, 80, 220))
    y = py + 170
    text(img, "events", (px, y), (180, 180, 180))
    for e in events[-5:]:
        y += 22
        text(img, e[:95], (px, y), (200, 200, 200), 0.42)
    for k, line in enumerate(("legend: orange = estimated robot + heading, white circle = 1 sigma",
                              "red = LiDAR obstacle (inflated), green = selected stone estimate",
                              "yellow = throne room / construction zones; magenta + grey = DEBUG truth")):
        text(img, line, (20, 500 + 20 * k), (170, 170, 170), 0.42)
    return img


def make(run_dir: Path, out: Path, fps=10.0, show_truth=True, key_times=None, until=None):
    run_dir = Path(run_dir)
    log = load_jsonl(run_dir / "controller.jsonl")
    truth_path = run_dir / "evaluation" / "ground_truth.jsonl"
    truth = Timeline(load_jsonl(truth_path)) if show_truth and truth_path.exists() else Timeline([])
    est = Timeline([r for r in log if r["kind"] == "estimate"])
    vis = Timeline([r for r in log if r["kind"] == "vision" and r.get("camera") == "robot"])
    lid = Timeline([r for r in log if r["kind"] == "lidar"])
    notable = [r for r in log if r["kind"] in ("transition", "hold_start", "grasp_result", "release", "target", "safe_stop", "level_update")]
    end_t = max(r["t"] for r in log) if until is None else until
    source = ReplaySensorSource(run_dir / "session", sensors={"robot"})
    frames = iter(source.measurements())
    current, nxt = None, next(frames, None)
    out.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))
    keys = sorted(key_times or [])
    stills = []
    t = 0.0
    info = {}
    try:
        while t <= end_t:
            while nxt is not None and nxt.metadata.acquisition_time_s <= t:
                current, nxt = nxt, next(frames, None)
            cam = cv2.imdecode(np.frombuffer(current.image, np.uint8), cv2.IMREAD_GRAYSCALE) if current is not None else None
            for r in notable:
                if r["kind"] == "target" and r["t"] <= t:
                    info["target"] = r
            events = [f"{r['t']:5.1f}s {r['kind']}: " + (r.get("state") or r.get("detail") or r.get("reason") or "") +
                      ("" if r["kind"] != "transition" else f" ({r.get('reason', '')})") for r in notable if r["t"] <= t]
            frame = render_frame(t, est.at(t), vis.at(t), lid.at(t), truth.at(t) if truth.rows else None, events, cam, info,
                                 show_truth)
            writer.write(frame)
            while keys and keys[0] <= t:
                stills.append(frame)
                keys.pop(0)
            t += 1.0 / fps
    finally:
        writer.release()
        source.close()
    if stills:
        small = [cv2.resize(s, (W // 2, H // 2)) for s in stills]
        while len(small) % 2:
            small.append(np.zeros_like(small[0]))
        rows = [np.hstack(small[i:i + 2]) for i in range(0, len(small), 2)]
        cv2.imwrite(str(out.with_suffix(".png")), np.vstack(rows))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--out", required=True)
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--no-truth", action="store_true", help="omit the DEBUG ground-truth layer")
    ap.add_argument("--keys", type=float, nargs="*", help="times (s) for the PNG contact sheet; default: state transitions")
    ap.add_argument("--until", type=float, help="end time (s); default: 3 s after the last FSM transition")
    args = ap.parse_args(argv)
    log = load_jsonl(Path(args.run_dir) / "controller.jsonl")
    transitions = [r["t"] for r in log if r["kind"] == "transition"]
    keys = args.keys if args.keys is not None else [t + 0.3 for t in transitions][-8:]
    until = args.until if args.until is not None else (transitions[-1] + 3.0 if transitions else None)
    print(make(Path(args.run_dir), Path(args.out), args.fps, not args.no_truth, keys, until))


if __name__ == "__main__":
    main()
