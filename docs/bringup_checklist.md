# Hardware bring-up checklist

Do these in order. Each stage has a pass check. **Props off until stage 8.**
Commands run from the repo root on the Pi unless noted.

## 0. AprilTags (print today)
- [ ] Print `tags/pad_tag0_160mm_letter.pdf`, `tags_100mm_letter.pdf`, `tags_50mm_letter.pdf`
      at **100% / actual size** on matte paper. Tape flat on cardboard / foam board.
- [ ] Print `tags/charuco_5x7_30mm_letter.pdf` the same way (this is for calibration, not landing).
- [ ] Send `tags/pad_layout_600x450mm.pdf` to a print shop (600x450 mm, matte, mounted on foam board / coroplast).
- [ ] **Measure every black square with a ruler** and write it on the back. Use the measured value with `--size`.
- Pass: rulers match the label within 1 mm.

| File | IDs | Black square | Use |
|---|---|---|---|
| pad_layout_600x450mm | 0 + 1 | 360 mm + 100 mm | real pad: big one seen from ~10 m, small one (= landing point) for the last 1–2 m |
| pad_tag0_160mm_letter | 0 | 160 mm | bench / hand-held tests |
| tags_100mm_letter | 2–5 | 100 mm | spares, range tests |
| tags_50mm_letter | 6–17 | 50 mm | close-range tests, desk |

Regenerate with `python3 tools/make_tags.py --out tags`.

## 1. Firmware on the Pi
- [ ] Flash Raspberry Pi OS **Bookworm 64-bit Lite** (Imager: set hostname, user, Wi-Fi, SSH).
- [ ] `git clone https://github.com/Capstone2027/autonomy && cd autonomy && sudo deploy/provision_pi.sh`
      (`CAN_OSC=8000000` first if the HAT crystal reads 8 MHz). Reboot.
- [ ] `rpicam-hello --list-cameras` → shows **imx708**.
- [ ] `ip -details link show can0` → `state UP`, `bitrate 1000000`.
- [ ] `python3 tests/pi_benchmark.py --camera` → note JPEG time and tag fps.
- Pass: camera listed, can0 up, benchmark runs.

## 2. Camera calibration
- [ ] Mount the camera in its real holder (calibration changes if the lens is bumped).
- [ ] `python3 tools/calibrate_camera.py capture --count 25 --lens 1.0`
      (move the board around: corners, edges, tilted, 30–70% of the frame).
- [ ] `python3 tools/calibrate_camera.py solve calib_imgs --square-mm <measured>`
- Pass: **RMS < 0.5 px** (under 1.0 is usable). Bad shots are listed as "worst images"; delete and re-solve.
- Note: `--lens` sets the focus. Landing camera focus: ~1.0 (1 m) is a good start; keep it the same everywhere.

## 3. Tag detection with the real camera
- [ ] `python3 tools/tag_detect.py --calib config/camera_calibration.yaml --size 0=<measured m>`
- [ ] Hold the 160 mm tag at a tape-measured 1.00 m, then 2.00 m.
- Pass: distance within **±5 cm at 1 m, ±10 cm at 2 m**; x/y signs flip correctly when you move the tag right/down; fps ≥ 5.
- Range test outside: how far away does ID 0 (big pad) still detect? Write it down. Target ≥ 8 m.

## 4. Flight controller config ("the script for the flight controller")
- [x] Firmware: **ArduCopter 4.7.3** on the Cube Orange+ (flashed 2026-12-06 with QGroundControl; 4.7+ is required for `DroneCAN_Handle`).
- [ ] Wizard: frame type, accel cal, compass cal (outside, away from steel), radio cal, flight modes, ESC cal.
- [ ] Load `config/Hexsoon-edu450.param` (frame PIDs), write, reboot.
- [ ] Load `config/cube_params.param` (4S battery, CAN, LiDAR, failsafes), write, reboot.
- [ ] Close Mission Planner, plug the Cube into the Pi by USB, run `python3 tests/cube_bench.py`.
- Pass: all PASS (GPS needs sky; rangefinder needs stage 5).

## 5. Lua scripts
- [ ] Copy `lua/capstone_bridge.lua` to the SD card in the Cube: `APM/scripts/` (Mission Planner > Config > MAVftp, or the SD card in a reader).
      The TFmini-S uses ArduPilot's native driver (`RNGFND1_TYPE=20`), so no LiDAR script is needed.
- [ ] Reboot, then load `config/cube_params.param` **again** so the `CAPS_*` values (they appear only after the script has run once) are applied.
- [ ] Reboot. Messages tab should show each script starting, and no "out of memory" / "error".
- [ ] LiDAR: wave a hand under it, `RNGFND1` distance changes (Mission Planner Status tab: `sonarrange`).
- [ ] Bridge: `candump can0` on the Pi shows frames from node 10; Pi state machine sees DRONE_STATE.
- [ ] Watchdog test: stop the Pi script → Cube says "Pi lost" within 2 s.
- Pass: all four.

## 6. Pi autonomy script ↔ real Cube (bench, props off)
- [ ] Start the Pi script in bench mode. Send ARM → CmdAck **REFUSED** while contacts are live (power board says docked).
- [ ] Undocked (`sim/fake_power_board.py --undocked` or the real board) → ARM → CmdAck OK, motors idle → DISARM.
- [ ] Feed `tag_detect` output: hold the tag under the camera, LAND_TARGET x/y follow the tag on `candump`.
- Pass: interlock works, ARM/DISARM round trip, LAND_TARGET values sensible.

## 7. Power controller + battery pack
- [x] Battery: 4S2P Molicel 21700 pack, 14.8 V nominal, 8.4 Ah, XT60 (already set in `cube_params.param`).
- [ ] PM02 cable: GH↔Molex to Cube POWER 1. **Multimeter first: 5.2 V between pins 1–2 and 5–6** before plugging in.
- [ ] Voltage cal: multimeter on the pack, set `BATT_VOLT_MULT` until the Cube matches (±0.05 V).
- [ ] Current cal: after a hover / bench load, compare mAh used vs what the charger puts back, adjust `BATT_AMP_PERVLT`.
- [ ] Power board: on the bus (`candump` shows node 30 ChargeStatus at 1 Hz). STOP turns contacts off; START refused undocked.
- [ ] CAN bus resistance with everything off: **~60 Ω** between CAN-H and CAN-L.
- Pass: voltage matches, current within ~10%, power board talks, 60 Ω.

## 8. First real flights (props on)
Check Transport Canada rules first (basic certificate, drone registration if 250 g – 25 kg, away from people, below 122 m, in sight).
- [ ] Manual hover in **Stabilize → AltHold → Loiter**, 2 m, open field. Check no oscillation, battery reading sane.
- [ ] RTL test with the RC switch.
- [ ] Guided hover over the 800 mm pad at 5 m: `tag_detect` sees ID 0, logged x/y make sense. **No auto-landing yet.**
- [ ] Precision descent with RC override ready, from 3 m, then 5 m, then 10 m.
- [ ] Full mission: 2–3 waypoints, capture images, return, precision land.
- Pass: lands within **10 cm** of the + on the pad, 5 times in a row.

## Still to do in the simulator (no hardware needed)
- [x] Bridge test in SITL: `tests/test_bridge_sitl.py` 9/9 pass.
- [x] Precision loiter and landing in SITL, calm and 5 m/s gusts.
