#!/usr/bin/env python3
"""Replay one simulated landing and make the slide visuals.

    python3 sim/precland_viz.py --seed 1 --out viz/        # landing.gif + camera_*.png
    python3 sim/precland_viz.py --results mc_66_0.06.json --scatter viz/touchdowns.png

The GIF shows what the Pi camera sees (tags outlined by the real detector) next to a top-down
view of the drone closing in on the pad.
"""
import argparse
import json
import math
import os
import shutil
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import precland_sim as P  # noqa: E402

TEAL = (122, 94, 14)      # BGR of 0E5E7A
GREEN = (80, 170, 40)
ORANGE = (40, 140, 240)


def overlay(img, det):
    out = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    ids = []
    for d in det.detect(img):
        if d.tag_id not in P.TAGS:
            continue
        pts = d.corners.astype(int)
        cv2.polylines(out, [pts], True, GREEN, 2)
        tr = pts[:, 0].max() + 4, pts[:, 1].min() + 4
        cv2.putText(out, str(d.tag_id), (int(tr[0]), int(tr[1]) + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.55, GREEN, 2)
        ids.append(d.tag_id)
    cv2.drawMarker(out, (int(P.CX), int(P.CY)), (255, 255, 255), cv2.MARKER_CROSS, 18, 1)
    return out, sorted(ids)


def topdown(pos, trail, size=360, span=2.8):
    img = np.full((size, size, 3), 250, np.uint8)
    s = size / (2 * span)
    to_px = lambda n, e: (int(size / 2 + e * s), int(size / 2 - n * s))
    half = P.PAD_MM / 2000
    cv2.rectangle(img, to_px(half, -half), to_px(-half, half), (210, 210, 210), -1)
    for tid, (e, n, sz) in P.TAGS.items():
        cv2.rectangle(img, to_px(n + sz / 2, e - sz / 2), to_px(n - sz / 2, e + sz / 2), (40, 40, 40), -1)
    for i in range(1, len(trail)):
        cv2.line(img, to_px(*trail[i - 1]), to_px(*trail[i]), TEAL, 2)
    cv2.circle(img, to_px(*pos), 6, ORANGE, -1)
    cv2.putText(img, "top-down, 1 grid = 1 m", (8, size - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (90, 90, 90), 1)
    for k in range(-2, 3):
        x = int(size / 2 + k * s)
        cv2.line(img, (x, 0), (x, size), (225, 225, 225), 1)
        cv2.line(img, (0, x), (size, x), (225, 225, 225), 1)
    return img


def replay(seed, wind, hfov, out):
    tmp = os.path.join(out, "_frames")
    shutil.rmtree(tmp, ignore_errors=True)
    P.set_lens(hfov)
    res = P.run_once((seed, wind, 2.5, tmp, hfov))
    det = P.get_detector()
    files = sorted(f for f in os.listdir(tmp) if f.endswith(".png"))
    traj = res["traj"]             # every 2nd tick: t, n, e, h, yaw, seen
    frames, trail = [], []
    for i, f in enumerate(files):
        row = traj[min(i // 2, len(traj) - 1)]
        n, e, h = row[1], row[2], row[3]
        trail.append((n, e))
        cam, ids = overlay(cv2.imread(os.path.join(tmp, f), 0), det)
        label = f"h = {h:4.1f} m   tags seen: {','.join(map(str, ids)) if ids else '-'}"
        if not ids and h < 1.0:
            label = f"h = {h:4.1f} m   blind final descent (LiDAR height)"
        cv2.rectangle(cam, (0, 0), (P.W, 30), (255, 255, 255), -1)
        cv2.putText(cam, label, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (30, 30, 30), 1, cv2.LINE_AA)
        frame = np.hstack([cam, np.full((P.H, 12, 3), 255, np.uint8), topdown((n, e), trail)])
        frames.append(frame)
        if i % 4 == 0 or i == len(files) - 1:
            pass
    # stills at chosen heights
    for target in (8.0, 3.0, 1.2):
        k = min(range(len(files)), key=lambda i: abs(traj[min(i // 2, len(traj) - 1)][3] - target))
        cv2.imwrite(os.path.join(out, f"camera_{target:.1f}m.png"), frames[k][:, :P.W])
    # landing GIF (every 2nd frame -> 5 fps real-time x2)
    from PIL import Image
    pil = [Image.fromarray(cv2.cvtColor(cv2.resize(f, None, fx=0.75, fy=0.75, interpolation=cv2.INTER_AREA),
                                        cv2.COLOR_BGR2RGB)).quantize(64) for f in frames[::3]]
    pil += [pil[-1]] * 10
    pil[0].save(os.path.join(out, "landing.gif"), save_all=True, append_images=pil[1:], duration=150, loop=0,
                optimize=True)
    shutil.rmtree(tmp, ignore_errors=True)
    print(f"seed {seed}: {res['outcome']}, touchdown error {100 * math.hypot(res['dn'], res['de']):.1f} cm, "
          f"yaw {res['yaw_err']:.1f} deg, {len(frames)} frames")
    return res


def scatter(results, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(4.6, 4.6), dpi=200)
    for f, color, label in results:
        r = json.load(open(f))
        landed = [x for x in r if x["outcome"] == "landed"]
        ok = sum(x["success"] for x in r)
        ax.scatter([100 * x["de"] for x in landed], [100 * x["dn"] for x in landed], s=14, alpha=0.75,
                   color=color, label=f"{label}: {ok}/{len(r)} in spec", edgecolors="none")
    ax.add_patch(plt.Rectangle((-10, -10), 20, 20, fill=False, lw=1.6, ls="--", color="#1F242B"))
    ax.text(-9.5, 10.8, "funnel capture ±10 cm", fontsize=8, color="#1F242B")
    ax.set_xlim(-30, 30)
    ax.set_ylim(-30, 30)
    ax.set_aspect("equal")
    ax.set_xlabel("east error (cm)", fontsize=9)
    ax.set_ylabel("north error (cm)", fontsize=9)
    ax.tick_params(labelsize=8)
    ax.grid(color="#E3E7EA", lw=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.legend(fontsize=7.5, loc="lower left", frameon=False)
    fig.tight_layout()
    fig.savefig(path)
    print("wrote", path)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--wind", type=float, default=0.05)
    ap.add_argument("--hfov", type=float, default=66)
    ap.add_argument("--out", default="viz")
    ap.add_argument("--results", nargs="*", help="json files from precland_sim.py for the scatter plot")
    ap.add_argument("--labels", nargs="*")
    ap.add_argument("--scatter")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    if a.results:
        colors = ["#0E5E7A", "#E07A1F", "#6B8E23", "#8A99A6"]
        scatter(list(zip(a.results, colors, a.labels or a.results)), a.scatter or os.path.join(a.out, "touchdowns.png"))
    else:
        replay(a.seed, a.wind, a.hfov, a.out)
    os._exit(0)
