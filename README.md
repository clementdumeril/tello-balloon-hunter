# Bumplebee: playing tetherball with a DJI Tello

**EECS C106A / 206A, Fall 2026, team 27:** Clement Dumeril, Miles Young, Nix Gandham, Samina Farheen.

A red balloon hangs from the ceiling on a string. A DJI Tello waits beside it, predicts where the swinging balloon
will be, dashes into it, brakes, flies to its other waiting point and strikes again. On December 8 it hit the balloon
53 times in 54 strikes over four flights, including 19 out of 19 in 4 min 16 s.

**Project page, with the demo video, the diagrams and the results:
[clementdumeril.github.io/tello-balloon-hunter](https://clementdumeril.github.io/tello-balloon-hunter/)**

## How it works

- **Localization.** 38 ArUco markers on two walls form the map. In every Tello image, one joint PnP over the
  corners of all the visible markers gives the drone's pose.
- **EKF.** State `[x y z vx vy vz yaw b dx dy]`. It predicts with the identified model of the drone and the commands
  really sent 0.35 s earlier, and applies each marker pose 0.20 s in the past, replaying the stored commands up to now.
  ToF height and IMU yaw are fused too.
- **Identified model.** Per horizontal axis, `tau dv/dt = K u(t - L_u) + d - v`, with `K` = 1.40 / 1.33,
  `tau` = 0.85 s, `L_u` = 0.35 s (`core/model.py`).
- **Control.** Feedforward (the model inverted, read `L_u` ahead) plus a PID on the EKF estimate, along quintic
  trajectories. Height: the inverted vertical model (dead zone 0.12) plus a P.
- **Balloon.** A fixed Logitech C922 finds the red balloon by colour; its distance comes from its apparent size.
  Its height follows from the string, and a damped-pendulum least-squares fit predicts the swing.
- **Strike cycle (duo mode).** Settle on P1 or P2, predict the balloon, plan the intercept, dash, brake, fly to the
  other point, repeat.

## Repository

```
src/tello_driver/         ROS 2 package: driver + safety filter, EKF, missions (hunt, strike), teleop, fake drone
  core/                   driver.py, safety.py, ekf_core.py, ekf_node.py, model.py, tether.py, balloons_node.py
  missions/               hunt.py (all balloon modes), strike.py (tracking controller), trajectory.py, tour.py
  sim/                    fake_tello.py, fake_world.py, fake_tether.py
  identification/         step_test.py, step_fit.py
src/aruco_localization/   ROS 2 package: marker map publisher, ArUco localizer (joint PnP)
src/balloon_detector/     YOLO balloon detection nodes (tested, not used in the final flights)
src/balloon_model/        tethered-balloon pendulum model with drag and impacts
config/                   marker map, camera calibrations, flight zones
tools/                    marker map, camera calibration, Logitech detector, flight report and video
scripts/wsl/              ROS 2 Jazzy setup in WSL
docs/print/               printable markers and checkerboard
tello.bat                 the launcher (Windows)
```

## Install

Windows 11 with WSL2 (Ubuntu 24.04), a USB Wi-Fi dongle connected to the Tello, a Logitech C922.

1. Clone the repository twice: on Windows (for `tello.bat` and the camera tools) and in WSL at
   `~/tello_ws/src/tello-balloon-hunter` (for ROS).
2. In WSL, install ROS 2 Jazzy and build:
   ```bash
   bash ~/tello_ws/src/tello-balloon-hunter/scripts/wsl/setup_ros_jazzy.sh
   cd ~/tello_ws && colcon build --symlink-install && source install/setup.bash
   ```
3. On Windows, the Python tools need `opencv-contrib-python`, `numpy`, `pyyaml` and `pillow`.

## Set up the room (once)

1. Print the markers (`docs/print/`) and put them on two walls, then measure the marker map:
   `python tools\room_mapper.py capture` and `python tools\room_mapper.py solve` → `config/markers.yaml`.
2. Calibrate the Tello camera: `python tools\calibrate_camera.py` → `config/tello_camera.yaml`.
3. The Logitech intrinsics come from a checkerboard (`config/ext_camera_intrinsics.json`); its pose is solved on
   the markers by `python tools\ext_camera.py locate` → `config/ext_camera.yaml`. `tello.bat` runs this at each start.
4. Hang the balloon and set its diameter (`BALLOON_D`) and the waiting points (the `duo` line) in `tello.bat`.

`config/markers.yaml` and `config/ext_camera.yaml` describe our room: measure your own.

## Fly

Double-click `tello.bat`, or run it from PowerShell with a mode:

```
tello.bat duo        the final mode: tetherball between P1 and P2, one strike from each in turn
tello.bat lane       tetherball from a lane of 4 points
tello.bat tether     tetherball from one hold point
tello.bat hunt       hunt a balloon carried around the room
tello.bat mock       the same stack on a fake drone (no Wi-Fi, no camera)
tello.bat video      the video of the last flight (3D room, drone camera, Logitech)
```

It starts the Logitech detector, connects the Wi-Fi dongle to the Tello, launches ROS and opens the mission window:
ENTER takes off, any key lands. By hand, in WSL:

```bash
ros2 launch tello_driver real.launch.py        # driver, localizer, EKF (mock:=true for the fake drone)
ros2 run tello_driver tello_teleop             # fly by hand: t take off, g land, x emergency
ros2 run tello_driver tello_hunt --ros-args -p tether:=true -p tether_lane:=true \
    -p face_yaw_deg:=-135.0 -p "lane:=[-0.22,1.92,-0.13,1.41]"   # duo mode, as tello.bat duo
python3 tools/flight_report.py                 # after a flight
```

Every command goes through the driver's safety filter (height band, ceiling, room obstacles, flight zone, camera
and pose failsafes). The driver refuses to take off when the drone's video is too slow.
