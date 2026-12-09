#!/usr/bin/env python3
"""Live AprilTag detection + pose -- the vision half of precision landing.

On the Pi with the camera (camera pointing down, as mounted):
    python3 tools/tag_detect.py --calib config/camera_calibration.yaml
On the Mac with a webcam or a test image:
    python3 tools/tag_detect.py --source 0          # webcam
    python3 tools/tag_detect.py --source pad.jpg    # still image

Prints per tag: id, x/y offset of the tag from the camera centre (m, camera frame:
+x right, +y down in the image), distance (m), and fps. Pass --show for a window
(needs a display). Tag sizes default to the landing pad: ID 0 = 0.360 m, ID 1 = 0.100 m,
and the letter-page test tags. MEASURE your prints and override with --size ID=metres.

Detection runs on a downscaled grey image (--detect-width, default 640) for speed on
the Pi 3 B+; pose uses the full calibration scaled to match.
"""
import argparse
import sys
import time

import cv2
import numpy as np
try:
    from pupil_apriltags import Detector
except ImportError:  # 32-bit Pi (Bullseye armv7l): no pupil wheel; pyapriltags has the same API and C library
    from pyapriltags import Detector

DEFAULT_SIZES = {0: 0.360, 1: 0.100, **{i: 0.100 for i in range(2, 6)}, **{i: 0.050 for i in range(6, 18)}}


def load_calib(path):
    vals = {}
    with open(path) as fh:
        for line in fh:
            line = line.split("#")[0].strip()
            if ":" in line:
                k, v = line.split(":", 1)
                vals[k.strip()] = v.strip()
    return {k: float(vals[k]) for k in ("width", "height", "fx", "fy", "cx", "cy")}


def frames(a):
    if a.source == "pi":
        from picamera2 import Picamera2
        from libcamera import controls
        cam = Picamera2()
        cfg = cam.create_video_configuration(
            main={"size": (a.width, a.height), "format": "RGB888"},
            sensor={"output_size": (2304, 1296)})
        cam.configure(cfg)
        cam.set_controls({"AfMode": controls.AfModeEnum.Manual, "LensPosition": a.lens})
        cam.start()
        while True:
            yield cam.capture_array()
    src = int(a.source) if a.source.isdigit() else a.source
    if isinstance(src, str) and src.lower().endswith((".png", ".jpg", ".jpeg")):
        img = cv2.imread(src)
        if img is None:
            sys.exit(f"cannot read {src}")
        while True:
            yield img
    cap = cv2.VideoCapture(src)
    while True:
        ok, f = cap.read()
        if not ok:
            return
        yield f


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default="pi", help="'pi', webcam index, or image/video path")
    ap.add_argument("--calib", help="config/camera_calibration.yaml (no file = rough guess, NOT for flight)")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--lens", type=float, default=1.0, help="same LensPosition used in calibration")
    ap.add_argument("--detect-width", type=int, default=640)
    ap.add_argument("--size", action="append", default=[], help="override tag size, e.g. --size 0=0.398")
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--once", action="store_true", help="process one frame and exit (for tests)")
    a = ap.parse_args()

    sizes = dict(DEFAULT_SIZES)
    for s in a.size:
        k, v = s.split("=")
        sizes[int(k)] = float(v)

    det = Detector(families="tag36h11", nthreads=4, quad_decimate=1.0, refine_edges=1)
    calib = load_calib(a.calib) if a.calib else None
    if calib is None:
        print("WARNING: no --calib, using a guessed focal length. Distances will be rough.")

    t_last, n = time.time(), 0
    for frame in frames(a):
        h, w = frame.shape[:2]
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        scale = min(1.0, a.detect_width / w)
        small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1 else gray
        if calib:
            s = scale * w / calib["width"]
            if abs(w / calib["width"] - h / calib["height"]) > 0.01:
                sys.exit(f"frame {w}x{h} has a different aspect than calibration "
                         f"{calib['width']:.0f}x{calib['height']:.0f} -- recalibrate")
            fx, fy, cx, cy = calib["fx"] * s, calib["fy"] * s, calib["cx"] * s, calib["cy"] * s
        else:
            sw = small.shape[1]
            fx = fy = sw * 0.85      # Camera Module 3 standard: ~66 deg HFOV
            cx, cy = sw / 2, small.shape[0] / 2

        # detect all ids once (pose needs per-tag size, so we redo pose per known size)
        found = det.detect(small)
        out = []
        for t in found:
            size = sizes.get(t.tag_id)
            if size is None:
                out.append(f"id {t.tag_id}: (unknown size, no pose)")
                continue
            pose = det.detect(small, estimate_tag_pose=True, camera_params=(fx, fy, cx, cy), tag_size=size)
            p = next((q for q in pose if q.tag_id == t.tag_id), None)
            if p is None:
                continue
            x, y, z = p.pose_t.flatten()
            out.append(f"id {t.tag_id}: x={x:+.3f} y={y:+.3f} dist={np.linalg.norm(p.pose_t):.3f} m "
                       f"margin={t.decision_margin:.0f}")
            if a.show:
                pts = (t.corners / scale).astype(int)
                cv2.polylines(frame, [pts], True, (0, 255, 0), 2)
                cv2.putText(frame, f"{t.tag_id} {z:.2f}m", tuple(pts[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        n += 1
        now = time.time()
        fps = n / (now - t_last) if now > t_last else 0
        print(f"[{fps:4.1f} fps] " + (" | ".join(out) if out else "no tags"), flush=True)
        if now - t_last > 2:
            t_last, n = now, 0
        if a.show:
            cv2.imshow("tags", frame)
            if cv2.waitKey(1) == 27:
                break
        if a.once:
            break


if __name__ == "__main__":
    main()
