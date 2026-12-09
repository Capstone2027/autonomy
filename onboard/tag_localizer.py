#!/usr/bin/env python3
"""AprilTag detection + pad localization on the Raspberry Pi (Camera Module 3, pointing straight down).

Finds the 5-tag plus pad (tools/make_tags.py -> pad_plus_800mm.pdf) and solves where the pad
centre is relative to the drone, using every visible tag corner at once (multi-tag PnP):

    x_m, y_m : pad centre in the drone's heading frame (x forward, y right, level), metres
    z_m      : camera height above the pad, metres
    yaw_rad  : how far the drone must yaw (clockwise +) to line up with the pad's "up" (ID 1 side)

That is exactly the LandTarget message the Cube's Lua bridge steers on.

    # on the Pi, streaming to the Cube:
    python3 onboard/tag_localizer.py --calib config/camera_calibration.yaml --iface can0
    # print only (no CAN), e.g. bench test with the printed pad:
    python3 onboard/tag_localizer.py --calib config/camera_calibration.yaml
    # Mac / laptop with an image or webcam:
    python3 onboard/tag_localizer.py --source pad.jpg --hfov 66

Camera mount: lens straight down at the drone's centre, TOP of the image = drone FORWARD.
"""
import argparse
import math
import os
import sys
import time

import cv2
import numpy as np
try:
    from pupil_apriltags import Detector
except ImportError:  # 32-bit Pi (Bullseye armv7l): no pupil wheel; pyapriltags has the same API and C library
    from pyapriltags import Detector

# ---------------- pad geometry (agreed with mech) ----------------
# tag id -> (east_m, north_m, black-square size m) on the printed pad; page "up" = north = ID 1
PAD_TAGS = {0: (0.0, 0.0, 0.360),
            1: (0.0, 0.330, 0.100),    # N (top of the printed page)
            2: (0.330, 0.0, 0.100),    # E
            3: (0.0, -0.330, 0.100),   # S
            4: (-0.330, 0.0, 0.100)}   # W

# pupil_apriltags corner order, as offsets in the tag's own page frame (x right, y down on the print),
# in units of half the black-square size.  Verified by tests/test_tag_localizer.py.
CORNER_UNIT = np.array([[1, -1], [-1, -1], [-1, 1], [1, 1]], dtype=np.float64)   # TR, TL, BL, BR


def pad_object_points(tag_id):
    """4 corners of a tag in the pad frame (x east, y south, z down), metres."""
    e, n, s = PAD_TAGS[tag_id]
    c = np.array([e, -n])
    pts = c + CORNER_UNIT * (s / 2)
    return np.column_stack([pts, np.zeros(4)])


def load_calib(path, width, height):
    """config/camera_calibration.yaml -> K, dist scaled to (width, height)."""
    vals = {}
    for line in open(path):
        line = line.split("#")[0].strip()
        if ":" in line:
            k, v = line.split(":", 1)
            vals[k.strip()] = v.strip()
    sx, sy = width / float(vals["width"]), height / float(vals["height"])
    if abs(sx - sy) > 0.01:
        sys.exit(f"calibration {vals['width']}x{vals['height']} has a different aspect than {width}x{height}")
    K = np.array([[float(vals["fx"]) * sx, 0, float(vals["cx"]) * sx],
                  [0, float(vals["fy"]) * sy, float(vals["cy"]) * sy], [0, 0, 1]])
    dist = np.array([float(v) for v in vals["dist"].strip("[]").split(",")]) if "dist" in vals else np.zeros(5)
    return K, dist


def guess_K(width, height, hfov_deg):
    f = (width / 2) / math.tan(math.radians(hfov_deg / 2))
    return np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1]]), np.zeros(5)


class PadLocalizer:
    def __init__(self, K, dist, min_margin=20, max_reproj_px=3.0):
        self.K, self.dist = K, dist
        self.det = Detector(families="tag36h11", nthreads=2, quad_decimate=1.0, refine_edges=1)
        self.min_margin = min_margin
        self.max_reproj = max_reproj_px

    def locate(self, gray, roll=None, pitch=None, height=None):
        """Returns dict(x, y, z, yaw, ids, reproj_px) or None if the pad isn't seen.

        roll/pitch (rad, from the Cube's DRONE_STATE) make the horizontal offset accurate at height:
        with one small distant tag, PnP alone cannot tell tilt from offset (5 deg at 8 m = 70 cm).
        height (m, LiDAR) is used if given, else the PnP height.  Without roll/pitch the drone is
        assumed level (fine for bench tests, not for flight)."""
        dets = [d for d in self.det.detect(gray) if d.tag_id in PAD_TAGS and d.decision_margin >= self.min_margin]
        if not dets:
            return None
        obj = np.vstack([pad_object_points(d.tag_id) for d in dets])
        img = np.vstack([d.corners for d in dets]).astype(np.float64)
        # Planar targets have two pose solutions that fit almost equally well when only one small or
        # distant tag is visible (the "flip").  Keep the one where the camera looks nearly straight
        # down, which a landing drone always does (tilt < ~25 deg).
        n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, img, self.K, self.dist, flags=cv2.SOLVEPNP_IPPE)
        if n == 0:
            return None
        best, best_score = None, None
        for rv, tv, e in zip(rvecs, tvecs, np.ravel(errs)):
            Rc, _ = cv2.Rodrigues(rv)
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, (Rc @ np.array([0, 0, 1.0]))[2]))))
            if tilt > 25:
                continue
            score = e + 0.05 * tilt
            if best_score is None or score < best_score:
                best, best_score = (rv, tv), score
        if best is None:
            return None
        rvec, tvec = cv2.solvePnPRefineLM(obj, img, self.K, self.dist, best[0], best[1])
        proj, _ = cv2.projectPoints(obj, rvec, tvec, self.K, self.dist)
        reproj = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
        if reproj > self.max_reproj:
            return None
        R, _ = cv2.Rodrigues(rvec)
        C = (-R.T @ tvec).ravel()                 # camera centre in pad frame (x east, y south, z down)
        if C[2] >= 0:                            # camera must be above the pad
            return None
        fwd = R.T @ np.array([0, -1.0, 0])         # image up = drone forward, in pad frame
        f_h = fwd[:2] / (np.linalg.norm(fwd[:2]) + 1e-9)
        psi = math.atan2(f_h[0], -f_h[1])          # drone heading, clockwise from pad "up" (ID 1)
        z = float(-C[2]) if not height or height <= 0 else float(height)

        # horizontal offset: ray to each tag centre, levelled with the IMU attitude, scaled to height
        cam_to_body = np.array([[0, -1.0, 0], [1.0, 0, 0], [0, 0, 1.0]])
        r, p = (roll or 0.0), (pitch or 0.0)
        Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
        Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
        level = Ry @ Rx @ cam_to_body
        cps, sps = math.cos(psi), math.sin(psi)
        centres = cv2.undistortPoints(np.array([[d.center] for d in dets], np.float64), self.K, self.dist).reshape(-1, 2)
        est, w = np.zeros(2), 0.0
        for d, (u, v) in zip(dets, centres):
            ray = level @ np.array([u, v, 1.0])
            if ray[2] <= 1e-3:
                continue
            rel = ray[:2] * (z / ray[2])                       # tag centre, heading frame (fwd, right)
            e, n, size = PAD_TAGS[d.tag_id]
            tag_h = np.array([n * cps + e * sps, -n * sps + e * cps])
            est += size * (rel - tag_h)
            w += size
        if w == 0:
            return None
        x, y = est / w
        return {"x": float(x), "y": float(y), "z": z,
                "yaw": math.atan2(math.sin(-psi), math.cos(-psi)),
                "ids": sorted(d.tag_id for d in dets), "reproj_px": reproj}


def frames(a):
    """Yields (gray image, capture time)."""
    if a.source == "pi":
        from picamera2 import Picamera2
        from libcamera import controls
        cam = Picamera2()
        cfg = cam.create_video_configuration(main={"size": (1280, 720), "format": "YUV420"},
                                             lores={"size": (a.width, a.height), "format": "YUV420"},
                                             sensor={"output_size": (2304, 1296)}, buffer_count=3)
        cam.configure(cfg)
        cam.set_controls({"AfMode": controls.AfModeEnum.Manual, "LensPosition": a.lens,
                          "FrameRate": a.fps})
        cam.start()
        while True:
            t = time.monotonic()
            yuv = cam.capture_array("lores")
            yield yuv[:a.height, :a.width], t
    src = int(a.source) if a.source.isdigit() else a.source
    if isinstance(src, str) and src.lower().endswith((".png", ".jpg", ".jpeg")):
        img = cv2.imread(src, cv2.IMREAD_GRAYSCALE)
        if img is None:
            sys.exit(f"cannot read {src}")
        img = cv2.resize(img, (a.width, a.height))
        while True:
            yield img, time.monotonic()
    cap = cv2.VideoCapture(src)
    while True:
        ok, f = cap.read()
        if not ok:
            return
        yield cv2.resize(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY), (a.width, a.height)), time.monotonic()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default="pi", help="'pi', webcam index, or image/video path")
    ap.add_argument("--calib", help="config/camera_calibration.yaml (no file: guess from --hfov, bench only)")
    ap.add_argument("--hfov", type=float, default=66, help="66 Camera Module 3, 102 Camera Module 3 Wide")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=360)
    ap.add_argument("--fps", type=float, default=15)
    ap.add_argument("--lens", type=float, default=0.5, help="LensPosition (dioptres): 0.5 = focus ~2 m")
    ap.add_argument("--iface", help="CAN interface to stream LandTarget on (can0 / vcan0 / mcast:0)")
    ap.add_argument("--once", action="store_true")
    a = ap.parse_args()

    K, dist = load_calib(a.calib, a.width, a.height) if a.calib else guess_K(a.width, a.height, a.hfov)
    if not a.calib:
        print("WARNING: no --calib, using a guessed focal length (bench only, not for flight)")
    loc = PadLocalizer(K, dist)
    bus = None
    if a.iface:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from airside_bus import AirsideBus
        bus = AirsideBus(a.iface)

    n, t0 = 0, time.monotonic()
    for gray, t_cap in frames(a):
        st = bus.state if (bus and bus.cube_alive(0.5)) else None
        r = loc.locate(gray, st.roll_rad if st else None, st.pitch_rad if st else None,
                       st.rng_m if (st and 0.1 < st.rng_m < 11.5) else None)
        age_ms = int((time.monotonic() - t_cap) * 1000)
        if bus:
            if r:
                bus.send_land_target(r["x"], r["y"], r["z"], r["yaw"], True, len(r["ids"]), age_ms)
            else:
                bus.send_no_target()
            bus.spin(0)
        n += 1
        fps = n / max(1e-3, time.monotonic() - t0)
        if r:
            print(f"[{fps:4.1f} fps {age_ms:3d} ms] pad x={r['x']:+.3f} y={r['y']:+.3f} h={r['z']:.2f} m "
                  f"yaw={math.degrees(r['yaw']):+6.1f} deg tags={r['ids']} reproj={r['reproj_px']:.2f}px", flush=True)
        else:
            print(f"[{fps:4.1f} fps] no pad", flush=True)
        if a.once:
            break
    os._exit(0)


if __name__ == "__main__":
    main()
