#!/usr/bin/env python3
"""Pi 3 B+ bench numbers the design depends on (run on the Pi, camera connected).

    source ~/drone-venv/bin/activate
    python3 tests/pi_benchmark.py --camera            # JPEG save time + tag detection rate
    python3 tests/pi_benchmark.py --camera --n 20     # more samples

Reports:
  * full-resolution (4608 x 2592) capture + JPEG save time  -> sets the survey image interval (report assumes 2 s)
  * AprilTag detection rate on the 640 x 360 tracking stream -> sets the landing controller update rate (SITL used 15 fps)
"""
import argparse, os, statistics, tempfile, time


def bench_jpeg(cam, n):
    from picamera2 import Picamera2  # noqa: F401  (import check)
    cfg = cam.create_still_configuration(main={"size": (4608, 2592)})
    cam.switch_mode(cfg)
    times = []
    with tempfile.TemporaryDirectory() as d:
        for i in range(n):
            t0 = time.monotonic()
            cam.capture_file(os.path.join(d, f"img{i}.jpg"))
            times.append(time.monotonic() - t0)
    return times


def bench_tags(cam, n_frames):
    try:
        from pupil_apriltags import Detector
    except ImportError:
        from pyapriltags import Detector
    import cv2
    cfg = cam.create_video_configuration(main={"size": (640, 360), "format": "RGB888"},
                                         raw={"size": (2304, 1296)})
    cam.switch_mode(cfg)
    det = Detector(families="tag36h11", nthreads=4, quad_decimate=1.0)
    t0 = time.monotonic(); found = 0
    for _ in range(n_frames):
        gray = cv2.cvtColor(cam.capture_array("main"), cv2.COLOR_RGB2GRAY)
        found += len(det.detect(gray))
    dt = time.monotonic() - t0
    return n_frames / dt, found


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", action="store_true", help="run the camera benchmarks")
    ap.add_argument("--n", type=int, default=10, help="full-resolution JPEGs to save")
    ap.add_argument("--frames", type=int, default=150, help="tracking frames to run the detector on")
    a = ap.parse_args()
    if not a.camera:
        ap.error("pass --camera (a camera must be connected)")
    from picamera2 import Picamera2
    cam = Picamera2(); cam.start()
    try:
        j = bench_jpeg(cam, a.n)
        print(f"Full-res JPEG save: median {statistics.median(j):.2f} s, max {max(j):.2f} s over {len(j)}"
              f"   (report assumes 1 s save, 2 s interval)")
        fps, found = bench_tags(cam, a.frames)
        print(f"Tag detection @ 640x360: {fps:.1f} fps, {found} tags seen in {a.frames} frames"
              f"   (SITL used 15 fps; point the camera at a printed tag)")
    finally:
        cam.stop()


if __name__ == "__main__":
    main()
