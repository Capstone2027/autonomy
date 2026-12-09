#!/usr/bin/env python3
"""Camera-in-the-loop precision landing simulation on the 5-tag plus pad.

What is real:   the AprilTag detector (pupil_apriltags, tag36h11), the pad layout and tag sizes,
                the Camera Module 3 field of view at 640x360, ~10 Hz detection with one frame
                of latency, TFmini-S height noise, compass/attitude noise.
What is simple: drone dynamics (first-order velocity response + wind drift), rendering
                (flat pad on textured ground, sensor noise + blur, no shadows or glare).

    python3 sim/precland_sim.py --runs 200 --wind 0.15            # Monte Carlo
    python3 sim/precland_sim.py --runs 1 --seed 3 --save-frames out/   # one run, save camera frames

Pass/fail uses mech's funnel spec: |dx|, |dy| <= 10 cm and |yaw| <= 10 deg at touchdown.
"""
import argparse
import json
import math
import os
from multiprocessing import Pool

import cv2
import numpy as np
try:
    from pupil_apriltags import Detector
except ImportError:  # 32-bit Pi (Bullseye armv7l): no pupil wheel; pyapriltags has the same API and C library
    from pyapriltags import Detector

# ---------------- pad (the layout agreed with mech) ----------------
PAD_MM = 800
BIG_MM, SMALL_MM, ARM_MM = 360, 100, 330
# tag id -> (east_m, north_m, black-square size m) in the pad frame (pad "up" = north)
TAGS = {0: (0.0, 0.0, BIG_MM / 1000),
        1: (0.0, ARM_MM / 1000, SMALL_MM / 1000),    # N
        2: (ARM_MM / 1000, 0.0, SMALL_MM / 1000),    # E
        3: (0.0, -ARM_MM / 1000, SMALL_MM / 1000),   # S
        4: (-ARM_MM / 1000, 0.0, SMALL_MM / 1000)}   # W

# ---------------- camera: Pi Camera Module 3, 66 deg HFOV, 640x360 detection ----------------
W, H = 640, 360
CX, CY = W / 2, H / 2
FX = FY = 0.0
K = None


def set_lens(hfov_deg):
    """66 = Camera Module 3 standard, 102 = Camera Module 3 Wide (horizontal FOV)."""
    global FX, FY, K
    FX = FY = (W / 2) / math.tan(math.radians(hfov_deg / 2))
    K = np.array([[FX, 0, CX], [0, FY, CY], [0, 0, 1.0]])


set_lens(66)

DT = 0.1            # 10 Hz detection loop on the Pi 3 B+
SPEC_XY, SPEC_YAW = 0.10, 10.0


def _tag_img(tag_id, px):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(d, tag_id, px, borderBits=1)
    return cv2.aruco.drawMarker(d, tag_id, px, borderBits=1)


def make_textures(rng_seed=0):
    """Pad at 1 mm/px, ground at 20 mm/px (30 x 30 m)."""
    pad = np.full((PAD_MM, PAD_MM), 245, np.uint8)
    for tid, (e, n, s) in TAGS.items():
        px = int(round(s * 1000 / 8)) * 8
        img = _tag_img(tid, px)
        cx, cy = int(PAD_MM / 2 + e * 1000), int(PAD_MM / 2 - n * 1000)
        pad[cy - px // 2: cy - px // 2 + px, cx - px // 2: cx - px // 2 + px] = img
    rng = np.random.default_rng(rng_seed)
    g = rng.normal(0, 1, (1500, 1500)).astype(np.float32)
    g = cv2.GaussianBlur(g, (0, 0), 2) * 50 + cv2.GaussianBlur(rng.normal(0, 1, (1500, 1500)).astype(np.float32), (0, 0), 15) * 300
    ground = np.clip(110 + g, 40, 180).astype(np.uint8)
    return pad, ground


def rot_wb(yaw, pitch, roll):
    """Body->world (NED), ZYX."""
    cy, sy, cp, sp, cr, sr = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


R_BC = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])   # camera->body: x_c=right, y_c=back, z_c=down


def project(pts_ne, pos_ne, h, yaw, pitch, roll):
    """Ground points (N,E) -> pixels."""
    R = rot_wb(yaw, pitch, roll) @ R_BC                  # camera->world
    C = np.array([pos_ne[0], pos_ne[1], -h])
    P = np.column_stack([pts_ne[:, 0], pts_ne[:, 1], np.zeros(len(pts_ne))]) - C
    pc = P @ R                                            # world->camera (R^T * p)
    uv = (K @ pc.T).T
    return uv[:, :2] / uv[:, 2:3]


def render(pad, ground, pos_ne, h, yaw, pitch, roll, rng):
    def warp(tex, mm_per_px):
        s = tex.shape[0]
        half = s * mm_per_px / 2000
        # texture corners TL, TR, BR, BL -> ground (N, E)
        corners_ne = np.array([[half, -half], [half, half], [-half, half], [-half, -half]])
        uv = project(corners_ne, pos_ne, h, yaw, pitch, roll)
        src = np.float32([[0, 0], [s, 0], [s, s], [0, s]])
        M = cv2.getPerspectiveTransform(src, uv.astype(np.float32))
        img = cv2.warpPerspective(tex, M, (W, H), flags=cv2.INTER_AREA if h > 3 else cv2.INTER_LINEAR,
                                  borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        mask = cv2.warpPerspective(np.full_like(tex, 255), M, (W, H), flags=cv2.INTER_NEAREST)
        return img, mask

    gimg, _ = warp(ground, 20)
    pimg, pmask = warp(pad, 1)
    img = np.where(pmask > 0, pimg, gimg).astype(np.float32)
    gain = rng.uniform(0.75, 1.15)
    img = img * gain + rng.normal(0, 4, img.shape)
    blur = rng.uniform(0.4, 1.1)
    img = cv2.GaussianBlur(img, (0, 0), blur)
    return np.clip(img, 0, 255).astype(np.uint8)


# yaw sign/offset of pupil corner order, calibrated once
_YAW_REF = None


def tag_angle(det):
    c = det.corners
    v = c[1] - c[0]
    return math.atan2(v[1], v[0])


def measure(img, det, h_meas, att_meas):
    """Return (pad centre rel. to drone in N,E [m], drone yaw rel. pad [rad], ids) or None."""
    dets = det.detect(img)
    yaw_m, pitch_m, roll_m = att_meas
    R = rot_wb(yaw_m, pitch_m, roll_m) @ R_BC
    ests, wts, yaws, ids = [], [], [], []
    for d in dets:
        if d.tag_id not in TAGS or d.decision_margin < 20:
            continue
        e, n, s = TAGS[d.tag_id]
        ray = R @ np.array([(d.center[0] - CX) / FX, (d.center[1] - CY) / FY, 1.0])
        if ray[2] <= 0:
            continue
        rel = ray[:2] * (h_meas / ray[2])            # tag rel. drone (N,E)
        ests.append(rel - np.array([n, e]))           # pad centre rel. drone
        wts.append(s)
        side = np.linalg.norm(d.corners[1] - d.corners[0])
        if side >= 25:                                # heading only from tags big enough in the image
            a = tag_angle(d)
            yaws.append((math.atan2(math.sin(_YAW_REF[1] * (a - _YAW_REF[0])), math.cos(_YAW_REF[1] * (a - _YAW_REF[0]))), s))
        ids.append(d.tag_id)
    if not ests:
        return None
    w = np.array(wts)
    rel = (np.array(ests) * w[:, None]).sum(0) / w.sum()
    yaw_rel = None
    if yaws:
        ya, yw = np.array([y for y, _ in yaws]), np.array([q for _, q in yaws])
        yaw_rel = math.atan2((np.sin(ya) * yw).sum(), (np.cos(ya) * yw).sum())
    return rel, yaw_rel, ids


def calibrate_yaw(pad, ground, det):
    global _YAW_REF
    rng = np.random.default_rng(0)
    a = []
    for yaw in (0.0, math.radians(20)):
        img = render(pad, ground, (0, 0), 3.0, yaw, 0, 0, rng)
        d0 = [d for d in det.detect(img) if d.tag_id == 0][0]
        a.append(tag_angle(d0))
    sign = 1 if math.sin(a[1] - a[0]) > 0 else -1
    _YAW_REF = (a[0], sign)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def run_once(args):
    seed, wind, gps_err, save_dir, hfov = args
    set_lens(hfov)
    rng = np.random.default_rng(seed)
    pad, ground = make_textures(seed)
    det = get_detector()
    if _YAW_REF is None:
        calibrate_yaw(pad, ground, det)

    # start: arrived over home by GPS, so offset by GPS error, random heading, 10 m up
    r, th = gps_err * math.sqrt(rng.uniform()), rng.uniform(0, 2 * math.pi)
    pos = np.array([r * math.cos(th), r * math.sin(th)])       # drone N,E relative to pad centre
    gps_bias = -pos + rng.normal(0, 0.3, 2)                     # GPS thinks it's (nearly) over home
    h, yaw = 10.0, rng.uniform(-math.pi, math.pi)
    vel = np.zeros(2)
    drift = np.zeros(2)
    pitch = roll = 0.0
    t, last_seen, acquired = 0.0, -99.0, False
    pending = None                         # one frame of latency
    traj, first_h = [], None
    integ = np.zeros(2)
    blind = False
    last_err = 9.0
    blind_h = None
    outcome = "timeout"

    while t < 120:
        # ---- sensors (from the frame captured last tick) ----
        img = render(pad, ground, pos, h, yaw, pitch, roll, rng)
        h_meas = max(0.0, h * (1 + rng.normal(0, 0.01)) + rng.normal(0, 0.01))
        att = (yaw + rng.normal(0, math.radians(2)), pitch + rng.normal(0, math.radians(0.5)),
               roll + rng.normal(0, math.radians(0.5)))
        m = measure(img, det, h_meas, att) if not blind else None
        meas, pending = pending, m
        if save_dir is not None:
            save_frame(save_dir, len(traj), img, m, h)

        # ---- controller (what the Lua bridge will run) ----
        vz = 0.0
        yaw_rate = 0.0
        if blind:
            v_cmd, vz = 0.5 * integ, 0.4               # committed: hold learned wind correction, descend
        elif meas is not None:
            rel, yaw_rel, _ = meas
            acquired, last_seen = True, t
            last_err = float(np.linalg.norm(rel))
            if first_h is None:
                first_h = h
            err = np.linalg.norm(rel)
            integ = np.clip(integ + rel * DT, -0.4, 0.4)
            vmax = 1.0 if h > 3 else 0.5
            v_cmd = 1.1 * rel + 0.5 * integ
            n = np.linalg.norm(v_cmd)
            if n > vmax:
                v_cmd *= vmax / n
            yaw_ok = yaw_rel is not None and abs(yaw_rel) < math.radians(15 if h > 2 else 6)
            if yaw_rel is not None:
                yaw_rate = np.clip(-1.5 * yaw_rel, -math.radians(40), math.radians(40))
            if err < max(0.05, 0.08 * h) and (yaw_ok or (yaw_rel is None and h > 3)):
                vz = 0.8 if h > 4 else (0.5 if h > 1.5 else 0.25)
                if h <= 0.3:
                    blind, blind_h = True, h
        elif acquired and h < 1.0 and t - last_seen < 0.5 and last_err < 0.06:
            blind, blind_h = True, h                               # tags just left the view while centred: commit
            v_cmd, vz = 0.5 * integ, 0.4
        else:
            if not acquired:
                # fly to where GPS says home is, descend to 6 m and look
                v_cmd = np.clip(-0.8 * (pos + gps_bias), -1, 1)   # GPS position hold over home
                vz = 0.6 if h > 6 else 0.0
                if t > 25:
                    outcome = "never_acquired"
                    break
            else:
                v_cmd = np.zeros(2)
                if h > 3:
                    vz = 0.3 if t - last_seen > 0.5 else 0.0          # far away: keep closing in slowly
                else:
                    vz = -0.3 if t - last_seen > 1.5 else 0.0         # close: climb to reacquire
                if t - last_seen > 8:
                    outcome = "lost_target"
                    break

        # ---- dynamics ----
        tau = 0.45
        acc = (v_cmd - vel) / tau
        vel = vel + acc * DT
        # residual velocity error left after the Cube's own GPS-velocity loop (gusts), m/s rms = wind
        drift += (-drift / 1.0) * DT + wind * math.sqrt(2 * DT / 1.0) * rng.normal(0, 1, 2)
        pos = pos + (vel + drift) * DT
        h = max(0.0, h - vz * DT)
        yaw = wrap(yaw + yaw_rate * DT)
        a_tot = acc + drift / 1.0
        pitch = -math.atan2(a_tot[0], 9.81) + rng.normal(0, math.radians(0.7))
        roll = math.atan2(a_tot[1], 9.81) + rng.normal(0, math.radians(0.7))
        t += DT
        traj.append((t, pos[0], pos[1], h, yaw, meas is not None))
        if h <= 0.0:
            outcome = "landed"
            break

    yaw_err = math.degrees(wrap(yaw))
    ok = outcome == "landed" and abs(pos[0]) <= SPEC_XY and abs(pos[1]) <= SPEC_XY and abs(yaw_err) <= SPEC_YAW
    return {"seed": seed, "wind": wind, "outcome": outcome, "dn": float(pos[0]), "de": float(pos[1]),
            "yaw_err": yaw_err, "time": t, "acquire_h": first_h, "blind_h": blind_h, "success": bool(ok),
            "traj": [[round(v, 3) if isinstance(v, float) else v for v in row] for row in traj[::2]]}


_DET = None


def get_detector():
    global _DET
    if _DET is None:
        _DET = Detector(families="tag36h11", nthreads=1, quad_decimate=1.0, refine_edges=1)
    return _DET


def save_frame(d, i, img, m, h):
    os.makedirs(d, exist_ok=True)
    cv2.imwrite(os.path.join(d, f"f{i:04d}.png"), img)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=100)
    ap.add_argument("--wind", type=float, default=0.05,
                    help="residual drift after the Cube's velocity loop, m/s rms (0.03 calm, 0.05 breezy, 0.08 gusty)")
    ap.add_argument("--hfov", type=float, default=66, help="66 = Camera Module 3, 102 = Camera Module 3 Wide")
    ap.add_argument("--gps-err", type=float, default=2.5, help="max GPS offset on arrival, m")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--save-frames")
    ap.add_argument("--out", default="precland_results.json")
    a = ap.parse_args()
    jobs = [(a.seed + i, a.wind, a.gps_err, a.save_frames, a.hfov) for i in range(a.runs)]
    with Pool() as p:
        res = p.map(run_once, jobs)
    ok = sum(r["success"] for r in res)
    landed = [r for r in res if r["outcome"] == "landed"]
    errs = [math.hypot(r["dn"], r["de"]) for r in landed]
    print(f"lens {a.hfov:.0f} deg, wind {a.wind} m/s: {ok}/{len(res)} within spec ({100 * ok / len(res):.0f}%)")
    if errs:
        print(f"  landed {len(landed)}, median error {100 * np.median(errs):.1f} cm, "
              f"95th pct {100 * np.percentile(errs, 95):.1f} cm, worst yaw {max(abs(r['yaw_err']) for r in landed):.1f} deg")
    print("  outcomes:", {o: sum(r['outcome'] == o for r in res) for o in set(r['outcome'] for r in res)})
    with open(a.out, "w") as fh:
        json.dump(res, fh)
    os._exit(0)   # skip the apriltag detector's destructor (known double-free at interpreter exit)


if __name__ == "__main__":
    main()
