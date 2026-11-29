#!/usr/bin/env python3
"""Calibrate the Pi Camera Module 3 with the ChArUco board (tags/charuco_5x7_30mm_letter.pdf).

Capture on the Pi (shows nothing, just grabs a frame every time you press Enter):
    python3 tools/calibrate_camera.py capture --out calib_imgs/ --count 25
Solve (Pi or Mac):
    python3 tools/calibrate_camera.py solve calib_imgs/ --square-mm 30 --marker-mm 22

IMPORTANT: calibrate at the SAME resolution, sensor mode and focus you will fly with.
Default here = 1280x720 from the full-FOV 2304x1296 binned mode, focus locked.
Writes config/camera_calibration.yaml. Good result: RMS reprojection error < 0.5 px.

Tips: 20-30 shots, board fills 30-70% of frame, tilt it up to ~45 deg, cover all corners
and edges of the image, keep it still (no motion blur), even lighting.
Works with OpenCV 4.6 (Pi apt) and 4.7+ (pip / Mac).
"""
import argparse
import glob
import os
import sys

import cv2
import numpy as np

CALIB_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
NEW_API = hasattr(cv2.aruco, "CharucoDetector")


def make_board(cols, rows, sq_m, mk_m):
    if NEW_API:
        return cv2.aruco.CharucoBoard((cols, rows), sq_m, mk_m, CALIB_DICT)
    return cv2.aruco.CharucoBoard_create(cols, rows, sq_m, mk_m, CALIB_DICT)


def detect(board, gray):
    """Return (charuco_corners, charuco_ids) or (None, None)."""
    if NEW_API:
        det = cv2.aruco.CharucoDetector(board)
        cc, ci, _, _ = det.detectBoard(gray)
    else:
        params = cv2.aruco.DetectorParameters_create()
        mc, mi, _ = cv2.aruco.detectMarkers(gray, CALIB_DICT, parameters=params)
        if mi is None or len(mi) < 4:
            return None, None
        _, cc, ci = cv2.aruco.interpolateCornersCharuco(mc, mi, gray, board)
    if ci is None or len(ci) < 8:
        return None, None
    return cc, ci


def cmd_capture(a):
    from picamera2 import Picamera2
    from libcamera import controls
    os.makedirs(a.out, exist_ok=True)
    cam = Picamera2()
    cfg = cam.create_still_configuration(
        main={"size": (a.width, a.height), "format": "RGB888"},
        sensor={"output_size": (2304, 1296)})
    cam.configure(cfg)
    cam.set_controls({"AfMode": controls.AfModeEnum.Manual, "LensPosition": a.lens})
    cam.start()
    print(f"Lens locked at LensPosition={a.lens} dioptres (~{100 / a.lens:.0f} cm focus) "
          "-- use the SAME value in tag_detect.py")
    n = 0
    while n < a.count:
        input(f"[{n + 1}/{a.count}] position board, press Enter... ")
        frame = cam.capture_array()
        path = os.path.join(a.out, f"calib_{n:02d}.png")
        cv2.imwrite(path, frame)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        cc, _ = detect(make_board(a.cols, a.rows, a.square_mm / 1000, a.marker_mm / 1000), gray)
        print(f"   saved {path}  corners found: {0 if cc is None else len(cc)}")
        n += 1
    cam.stop()


def cmd_solve(a):
    board = make_board(a.cols, a.rows, a.square_mm / 1000, a.marker_mm / 1000)
    files = sorted(glob.glob(os.path.join(a.folder, "*.png")) + glob.glob(os.path.join(a.folder, "*.jpg")))
    if not files:
        sys.exit(f"no images in {a.folder}")
    obj_pts, img_pts, size, used = [], [], None, []
    for f in files:
        gray = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        size = gray.shape[::-1]
        cc, ci = detect(board, gray)
        if cc is None:
            print(f"  skip {os.path.basename(f)} (board not found)")
            continue
        if NEW_API:
            op, ip = board.matchImagePoints(cc, ci)
        else:
            op = board.chessboardCorners[ci.flatten()].reshape(-1, 1, 3)
            ip = cc
        obj_pts.append(op.reshape(-1, 1, 3).astype(np.float32))
        img_pts.append(ip.reshape(-1, 1, 2).astype(np.float32))
        used.append(f)
    if len(used) < 8:
        sys.exit(f"only {len(used)} usable images -- need at least 8 (aim for 20+)")
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(obj_pts, img_pts, size, None, None)
    # per-image error, to spot bad shots
    errs = []
    for op, ip, r, t in zip(obj_pts, img_pts, rvecs, tvecs):
        proj, _ = cv2.projectPoints(op, r, t, K, dist)
        errs.append(float(np.sqrt(np.mean(np.sum((proj - ip) ** 2, axis=2)))))
    print(f"\nimages used: {len(used)}/{len(files)}   size: {size[0]}x{size[1]}")
    print(f"RMS reprojection error: {rms:.3f} px  ({'GOOD' if rms < 0.5 else 'OK' if rms < 1.0 else 'REDO'})")
    worst = sorted(zip(errs, used), reverse=True)[:3]
    print("worst images:", ", ".join(f"{os.path.basename(u)}={e:.2f}" for e, u in worst))
    print(f"fx={K[0, 0]:.1f} fy={K[1, 1]:.1f} cx={K[0, 2]:.1f} cy={K[1, 2]:.1f}")
    os.makedirs(os.path.dirname(a.yaml) or ".", exist_ok=True)
    with open(a.yaml, "w") as fh:
        fh.write("# written by tools/calibrate_camera.py -- only valid for this resolution + focus\n")
        fh.write(f"width: {size[0]}\nheight: {size[1]}\nlens_position: {a.lens}\n")
        fh.write(f"rms_px: {rms:.4f}\nimages: {len(used)}\n")
        fh.write(f"fx: {K[0, 0]:.4f}\nfy: {K[1, 1]:.4f}\ncx: {K[0, 2]:.4f}\ncy: {K[1, 2]:.4f}\n")
        fh.write("dist: [" + ", ".join(f"{v:.6f}" for v in dist.flatten()) + "]\n")
    print("wrote", a.yaml)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("capture", "solve"):
        p = sub.add_parser(name)
        p.add_argument("--cols", type=int, default=5)
        p.add_argument("--rows", type=int, default=7)
        p.add_argument("--square-mm", type=float, default=30.0, help="MEASURE the printed square")
        p.add_argument("--marker-mm", type=float, default=22.0)
        p.add_argument("--lens", type=float, default=1.0, help="LensPosition dioptres (1.0 = ~1 m)")
    pc = sub.choices["capture"]
    pc.add_argument("--out", default="calib_imgs")
    pc.add_argument("--count", type=int, default=25)
    pc.add_argument("--width", type=int, default=1280)
    pc.add_argument("--height", type=int, default=720)
    ps = sub.choices["solve"]
    ps.add_argument("folder")
    ps.add_argument("--yaml", default="config/camera_calibration.yaml")
    a = ap.parse_args()
    cmd_capture(a) if a.cmd == "capture" else cmd_solve(a)
