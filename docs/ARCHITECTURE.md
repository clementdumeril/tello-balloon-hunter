# Architecture

What runs, who talks to whom, and where each piece of code is. Everything below is implemented and flies.

## The idea in four steps

1. **See the markers** ([ARUCO.md](ARUCO.md)). The camera image goes to the ArUco localizer, which computes where the drone is in the room
   (`map` frame) from the marker map measured beforehand (`config/markers.yaml`).
2. **Know where it is all the time.** The EKF fuses that pose with the commands really sent, the distance sensor and
   the IMU heading. It compensates the ~0.5 s delay and keeps estimating for a few seconds without markers.
3. **Decide where to go.** A mission (or the teleop) asks for a velocity on `/tello/cmd_vel_safe`.
4. **Fly safely.** The driver passes every request through its safety chain, then sends it to the Tello.

## ROS 2 graph

```mermaid
flowchart LR
    T((Tello)) -- "video 30 fps, telemetry 10 Hz (Wi-Fi UDP)" --> D[tello_driver]
    D -- "/tello/image_raw, /tello/camera_info" --> L[aruco_localizer]
    M[marker_map_publisher] -- "static TF map → aruco_i" --> L
    L -- /aruco/pose --> E[tello_ekf]
    D -- "/tello/telemetry, /tello/rc_sent" --> E
    E -- "/ekf/pose, /ekf/velocity, /ekf/drift" --> D
    E -- /ekf/pose --> P
    L -- /aruco/nearest_marker --> D
    P[tello_hunt / tello_goto / tello_teleop] -- /tello/cmd_vel_safe --> D
    P -- "~/takeoff, ~/land" --> D
    D -- "rc commands 20 Hz" --> T
    C[Logitech: tools/ext_camera.py detect, Windows] -- "UDP 9870 balloons, 9871 image" --> B[tello_balloons]
    B -- /balloons --> P
    B -- "/balloons/markers, /balloons/image, static TF map → ext_camera_optical" --> R
    E --> R[RViz]
    L --> R
    D --> S[session_recorder]
```

| Node | File | Role |
|---|---|---|
| `tello_driver` | `core/driver.py` | Link to the drone (djitellopy), video, telemetry, takeoff + climb, landing; every command goes through `core/safety.py`; no camera image = no takeoff, hover after 1 s, land after 5 s |
| `aruco_localizer` | `aruco_localization/aruco_localizer.py` | One joint PnP over the corners of all visible markers → `/aruco/pose`; distance to the closest marker → `/aruco/nearest_marker` |
| `tello_ekf` | `core/ekf_node.py` + `core/ekf_core.py` | Drone state estimate, TF `map → base_link` |
| `marker_map_publisher` | `aruco_localization/marker_map_publisher.py` | Static TF of the markers and the camera mount; room scan and free space for RViz |
| `session_recorder` | `core/session_recorder.py` | Saves every flight in `~/tello_ws/sessions/<time>/` |
| `tello_balloons` | `core/balloons_node.py` | Balloons seen by the external (Logitech) camera, UDP from `tools/ext_camera.py detect` → `/balloons` (JSON, map frame), RViz spheres and image; static TF `map → ext_camera_optical` from `config/ext_camera.yaml` |
| missions / teleop | `missions/tour.py` (tour + goto), `missions/patrol.py`, `missions/strike.py`, `missions/hunt.py`, `core/teleop.py` | Velocity requests on `/tello/cmd_vel_safe`; all missions subclass `missions/base.py:Mission` |

All nodes are started by `src/tello_driver/launch/real.launch.py` (except the mission / teleop, run in a second
terminal). `mock:=true` replaces the Tello by `sim/fake_tello.py` + `sim/fake_world.py`: a virtual camera renders the real
marker map and the drone moves with the identified dynamics; every other node is the real one.

Package layout (`src/tello_driver/tello_driver/`, paths above are relative to it): `core/` runs on every flight,
`missions/` holds the flight programs (base class `Mission` in `missions/base.py`), `identification/` the step test
and the model fit, `sim/` the fake drone. Each `__init__.py` says why each of its files exists; the code book
(chapters 1 and 5) separates the nominal pipeline from the safety layer.

## What happens to a command (`core/safety.py`, 20 Hz)

```
request (mission / teleop, zero after 0.5 s without one)
 → climb after takeoff     the Tello stops at ~0.8 m: climb to 1.92 m (middle of the band) where the markers are in view
 → position hold           no horizontal request: hold where the drone stops; no vertical one: hold the height
 → ceiling                 never above 2.6 m (on the height predicted 1 s ahead)
 → height band             not more than 10 cm out of 1.70–2.15 m (the obstacle map is valid for 1.50–2.20 m)
 → flight zone             slow down, brake, push back before the obstacles of the room scan; blind: 0.15 m/s max
 → wall ahead              a marker closer than 0.7 m in the image (0.4 m with tello.bat hunt): no forward motion, back off
→ Tello (rc), and /tello/rc_sent (what was really sent: the EKF's input)
```

The position hold is needed because the Tello's own optical-flow hold does not work on the plain floor of the room.
It predicts the position 0.3 s ahead (command delay), inverts the identified model and cancels the drift learnt by
the EKF. `CommandFilter` has no ROS dependency, so it is tested offline (400 randomized flights with key mashing,
blind periods, wrong poses and model errors).

## Model and EKF

Identified on the real drone: per horizontal axis `tau dv/dt = K u(t - L) - v` with K ≈ 1.1, tau ≈ 0.55 s, and a
total delay of ~0.5 s from command to marker pose (0.30 s command + 0.20 s video).

EKF state `[x, y, z, vx, vy, vz, yaw, b, dx, dy]` (b: IMU heading offset; dx, dy: drift learnt while markers are seen,
bounded to 0.10 m/s and faded out without markers). Input: the commands really sent. Measurements: the marker pose,
applied at the time the image was taken and re-propagated to now (chi-square gate); the distance sensor (gated out
over furniture); the IMU heading. It starts on 3 consistent poses, or on the takeoff pad (`config/home.yaml`).

## Frames

| Frame | Parent | Published by |
|---|---|---|
| `map` | — | room frame: origin on the floor below marker 49, z up |
| `aruco_<id>` | `map` | marker_map_publisher (static), from `config/markers.yaml` |
| `base_link` | `map` | tello_ekf (filtered drone) |
| `base_link_aruco` | `map` | aruco_localizer (raw marker pose) |
| `tello_camera_optical` | `base_link` | marker_map_publisher (static), 5 cm ahead of the body |
| `ext_camera_optical` | `map` | tello_balloons (static), the fixed Logitech camera, from `config/ext_camera.yaml` |

## Missions

| Command | What it does |
|---|---|
| `tello_goto 49 35` | Takeoff anywhere ≥ 1 m from the walls, turn on the spot until markers are in view, fly to the room centre; for each marker: turn to face it, go ~0.9 m in front of it (nose kept on the marker), stop 1 s, back to the centre; then back above the takeoff pad and land |
| `tello_marker_tour` | Visit every marker of the map |
| `tello_strike` | Fast planned legs and strike / retreat on target markers (balloon rehearsal) |
| `tello_hunt` | The balloon hunt (start with `tello.bat hunt`): one turn to a fixed heading (-135 deg), patrol at 2.08 m by translation only; when the external camera sees the red balloon stable and reachable, dash through it, come back 0.5 m before it, land (code book, chapter "Balloons") |
| `tello_step_test` | Identification flight (velocity doublets), then `tello_step_fit` fits the model |

ENTER takes off, any key lands, Ctrl+C lands; markers lost: the drone turns to find them, lands after 12 s.

## Configuration and tools

| File | Made by |
|---|---|
| `config/markers.yaml` | `tools/room_mapper.py` (photos of the markers + bundle adjustment) |
| `config/tello_camera.yaml` | `tools/calibrate_camera.py` (checkerboard) |
| `config/flight_zone_band.yaml` (+ grid, png) | `tools/free_zone.py` on the phone scan of the room (`tools/room_mesh_to_map.py`, `tools/align_scan.py`) |
| `config/home.yaml` (local) | `tools/set_home.py`: the takeoff pad (marker 48), learnt from the first poses of each climb |
| `config/ext_camera.yaml` | `tools/ext_camera.py locate`: the Logitech's intrinsics and pose in `map`, solved on the wall markers |

Other tools: `tools/flight_report.py` (after a flight: markers in view, pose jumps, time in the band, hover spread,
mission tracking error), `tools/ekf_replay.py` (replays a flight through the EKF), `tools/make_print_sheets.py`
(printable markers, in `docs/print/`). Code style: `ruff.toml`, `ruff check .` must pass before a push.
