# Status of the flight code (Dec 5, 2026)

`main` holds the code of the flight of Dec 4 (20:41) that hit **3 red balloons out of 4**.
The details and the numbers are in the code book, chapter "The flights of December 3 and 4"
(`docs/book/Tello_Code_Book_v1.5.pdf`).

## What works

| Part | Simulation | Real drone (Dec 4) |
|---|---|---|
| Takeoff and climb to 1.80 m | Yes | Yes (slow: 18 s) |
| Move to the hold point, turn to the corner (-120 deg) | Yes | Yes, no loss of markers |
| Hold while waiting for the balloon | Yes | Yes, within 6 cm |
| Dash on the red balloon | Yes | 3 hits out of 4 |
| Way back after the dash | Yes | **Weak**: 35 cm median error, caused the last landing |
| Drone video | Yes | 14-30 images/s, never older than 0.7 s |
| Webcam sees the balloon | - | Yes |
| Flight recording and 3D flight video | Yes | Yes |

## What was fixed on Dec 3-4

- **Video**: `core/video_reader.py` never shows an image older than 0.3 s (djitellopy queued them: 5-10 s late).
- **Clock**: WSL's date clock jumps back 1-2 s; the code now uses `time.monotonic()` and steady ROS timers
  (`core/steady.py`).
- **Wi-Fi**: Windows dropped the drone's Wi-Fi after 65 s; `tools/wifi_keep.bat` (started by `tello.bat`)
  reconnects at once.
- **Hunt settings** (in `tello.bat`, no code change): 1.80 m, hold point (0.00, 1.70), heading -120 deg.

## Still to improve

1. The way back after a dash (too fast, position jumps of 40-50 cm).
2. Position jumps when the drone moves fast (motion blur, dim room).
3. Do not attack a new balloon before being back at the hold point.
4. The climb takes 18 s; the battery lasts about two hunts.

## Before a flight

- Charger plugged in, lid open (below ~20 % Windows' Battery Saver slows the video).
- `CAM` in `tello.bat` = the Logitech index on this PC (`python tools\ext_camera.py list`).
- Hold the red balloon **in front of the drone**, between it and the marker 39 wall, at 1.6-1.9 m.

## Room settings

The settings of the room are kept on each computer and are not up to date here:

| File | What it is |
|---|---|
| `config/markers.yaml` | Where the wall markers are (49 and 22 were measured again on Dec 4) |
| `config/ext_camera.yaml` | Where the webcam is (`tello.bat hunt` computes it again) |
| `config/home.yaml` | Where the takeoff pad is (`tools/set_home.py`) |

Ask Clement for the latest ones before a flight.

## World frames

The flight code uses the `map` frame of `config/markers.yaml` (origin on the floor, defined from marker 49).
The team's `tools/camera_pose_world.py` gives the webcam pose with the origin at the centre of marker 46.
Approximately: position in the 46 frame = position in `map` - (-1.249, 1.333, 1.549) (book, chapter 10).

## Commands (Windows, in the project folder)

| Command | What it does |
|---|---|
| `.\tello.bat mock` | Fake drone |
| `.\tello.bat hunt` | Real drone, without RViz |
| `.\tello.bat hunt rviz` | Real drone, with RViz |
| `.\tello.bat video` | 3D video of the last flight |

Real drone: keep it off until the launcher asks for it. Any key in the "Tello hunt" window lands it.

## Other branches

- Miles: `balloon-detector`
- Nix: `balloon_model` (balloon simulation with drag)

## Diagrams

Drawn from the running system in simulation: `docs/diagrams/tf_tree.png` and `docs/diagrams/ros_map.png`.
