# Status of the flight code (Dec 3, 2026)

This branch holds the same code as the real flight of Dec 3 (11:30). It is our latest flight code.

## What works

| Part | Simulation | Real drone |
|---|---|---|
| Takeoff and climb | Yes | Yes |
| 20 cm forward | Yes | Not verified (late video) |
| Turn left and hold in front of marker 39 | Yes | **No** |
| Hit the red balloon | Yes | **Never tested with this flight plan** |
| Webcam sees the balloon | - | Yes, one check: 11 cm off at 3.6 m |
| Flight recording | Yes | Yes, one flight |
| 3D flight video | Yes | Tried on a Nov 19 flight |

## Do not fly before this is fixed

On Dec 3 the drone video was **5 to 10 seconds late**. The drone made a full turn because it saw old images.
The PC reads about 20 of the 30 images sent per second, and the others wait in a queue.

## Room settings

The settings of the room are kept on each computer and are not up to date here:

| File | What it is |
|---|---|
| `config/markers.yaml` | Where the wall markers are |
| `config/ext_camera.yaml` | Where the webcam is (`tello.bat hunt` computes it again) |
| `config/home.yaml` | Where the takeoff pad is (`tools/set_home.py`) |

Ask Clement for the latest ones before a flight.

## Commands (Windows, in the project folder)

| Command | What it does |
|---|---|
| `.\tello.bat mock` | Fake drone |
| `.\tello.bat hunt` | Real drone, without RViz |
| `.\tello.bat hunt rviz` | Real drone, with RViz |
| `.\tello.bat video` | 3D video of the last flight |

Real drone: keep it off until the launcher asks for it. Any key in the "Tello hunt" window lands it.

## Not in this branch

- Miles: `balloon-detector`
- Samina, Nix and Miles: `webcam-aruco-pose`

## Diagrams

Drawn from the running system in simulation: `docs/diagrams/tf_tree.png` and `docs/diagrams/ros_map.png`.
