#!/usr/bin/env python3
"""Check the tag localizer against rendered views of the pad with known truth.
    python3 tests/test_tag_localizer.py
Renders the plus pad (same renderer as sim/precland_sim.py) from many drone poses
(offset, height, heading, tilt) and compares the localizer's output to the truth."""
import math
import os
import sys

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "sim"))
sys.path.insert(0, os.path.join(ROOT, "onboard"))
import precland_sim as S          # noqa: E402
import tag_localizer as T         # noqa: E402


def truth(pos_ne, h, yaw):
    """pad centre relative to drone in heading frame + yaw to align (drone yaw 0 = facing pad 'up')."""
    rn, re = -pos_ne[0], -pos_ne[1]
    c, s = math.cos(yaw), math.sin(yaw)
    return rn * c + re * s, -rn * s + re * c, h, math.atan2(math.sin(-yaw), math.cos(-yaw))


def main():
    S.set_lens(66)
    pad, ground = S.make_textures(0)
    loc = T.PadLocalizer(S.K, np.zeros(5))
    rng = np.random.default_rng(3)
    errs, yerrs, herrs, miss = [], [], [], 0
    cases = 0
    for h in (8.0, 5.0, 3.0, 1.5, 0.8):
        for _ in range(12):
            r = rng.uniform(0, 0.25 * h)
            th = rng.uniform(0, 2 * math.pi)
            pos = (r * math.cos(th), r * math.sin(th))
            yaw = rng.uniform(-math.pi, math.pi)
            pitch, roll = np.radians(rng.normal(0, 4, 2))
            img = S.render(pad, ground, pos, h, yaw, pitch, roll, rng)
            imu_noise = np.radians(rng.normal(0, 0.5, 2))     # Cube attitude error ~0.5 deg
            out = loc.locate(img, roll + imu_noise[0], pitch + imu_noise[1])
            cases += 1
            if out is None:
                miss += 1
                continue
            # truth: camera is the drone centre; tilt changes the camera centre only by ~0 (same point)
            tx, ty, th_, tyaw = truth(pos, h, yaw)
            errs.append(math.hypot(out["x"] - tx, out["y"] - ty))
            herrs.append(abs(out["z"] - th_))
            yerrs.append(abs(math.degrees(math.atan2(math.sin(out["yaw"] - tyaw), math.cos(out["yaw"] - tyaw)))))
    errs, yerrs, herrs = map(np.array, (errs, yerrs, herrs))
    print(f"{cases} views, {miss} not detected")
    print(f"position error: median {100 * np.median(errs):.1f} cm, max {100 * errs.max():.1f} cm")
    print(f"height error:   median {100 * np.median(herrs):.1f} cm, max {100 * herrs.max():.1f} cm")
    print(f"yaw error:      median {np.median(yerrs):.2f} deg, max {yerrs.max():.2f} deg")
    good = np.percentile(errs, 95) < 0.10 and yerrs.max() < 5 and miss <= cases * 0.1
    print("PASS" if good else "FAIL")
    os._exit(0 if good else 1)


if __name__ == "__main__":
    main()
