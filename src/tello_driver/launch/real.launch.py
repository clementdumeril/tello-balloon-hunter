"""Real drone: Tello driver + marker frames + ArUco localizer + RViz.

    ros2 launch tello_driver real.launch.py                      # real Tello, RViz
    ros2 launch tello_driver real.launch.py mock:=true           # fake drone: virtual camera in the marker map,
                                                                 # flies with the teleop (no hardware needed)
    ros2 launch tello_driver real.launch.py camera_info_file:=$HOME/tello_ws/src/tello-balloon-hunter/config/tello_camera.yaml

Then, in a second terminal:  ros2 run tello_driver tello_teleop
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

REPO = os.environ.get("TELLO_REPO", str(Path.home() / "tello_ws/src/tello-balloon-hunter"))
LOCAL_ROS_ENV = {"ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST", "FASTDDS_BUILTIN_TRANSPORTS": "LARGE_DATA",
                 # UDP on 127.0.0.1 only, packets <= 1400 bytes: WSL mirrored networking drops fragmented UDP on
                 # the loopback, and with Tailscale up no node could see the others (Nov 10)
                 "FASTRTPS_DEFAULT_PROFILES_FILE": os.path.join(get_package_share_directory("tello_driver"),
                                                                "config", "fastdds_local.xml")}


def setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    # Remove shared-memory segments left by ROS processes that were killed (Ctrl+C twice, crash, kill -9):
    # with the local-only settings, stale segments can silently block RViz from receiving anything.
    import subprocess
    try:
        subprocess.run(["fastdds", "shm", "clean"], timeout=15, capture_output=True)
    except Exception:  # noqa: BLE001
        pass
    share = get_package_share_directory("tello_driver")
    band = lc("band") == "true"
    zone = zone_file(lc("flight_zone"), band)
    climb = takeoff_height(lc("markers"), lc("takeoff_height"), zone if band else "")
    calib = lc("camera_info_file")
    if calib == "auto":
        default = Path(REPO) / "config" / "tello_camera.yaml"
        calib = str(default) if default.exists() else ""
    nodes = [
        Node(package="tello_driver", executable="tello_driver", output="screen",
             parameters=[{"mock": lc("mock") == "true", "camera_info_file": calib,
                          "mock_markers_file": lc("markers"),
                          "takeoff_height": climb,
                          "max_height": float(lc("max_height")), "flight_zone_file": zone,
                          "min_wall_distance": float(lc("min_wall")),
                          "low_latency_video": lc("low_latency_video") == "true"}]),
        Node(package="aruco_localization", executable="marker_map_publisher", output="screen",
             parameters=[{"markers_file": lc("markers"), "room_mesh": room_mesh(lc("room_mesh")),
                          "flight_zone_file": zone}]),
        # the EKF owns base_link (smooth, predicted between detections); the raw ArUco pose is base_link_aruco
        Node(package="tello_driver", executable="tello_ekf", output="screen"),
        Node(package="aruco_localization", executable="aruco_localizer", output="screen",
             parameters=[{"markers_file": lc("markers"), "child_frame": "base_link_aruco",
                          "debug_every_n": 1, "debug_scale": 0.5}]),   # every frame: the session video at ~15 fps
    ]
    if lc("record") == "true":
        nodes.append(Node(package="tello_driver", executable="session_recorder", output="screen"))
    if lc("balloons") == "true":  # balloons from the external camera (tools/ext_camera.py detect, Windows side)
        nodes.append(Node(package="tello_driver", executable="tello_balloons", output="screen"))
    if lc("rviz") == "true":
        nodes.append(Node(package="rviz2", executable="rviz2", output="log",
                          arguments=["-d", rviz_config_centred_on_markers(os.path.join(share, "config", "real.rviz"), lc("markers"))]))
    return nodes


def zone_file(arg, band=False):
    """Obstacle-free flight zone (tools/free_zone.py); 'auto' = config/flight_zone.yaml (band mode:
    config/flight_zone_band.yaml) if it exists, 'none' = off."""
    if arg == "none":
        return ""
    if arg == "3d":  # the L-shaped zone (union of boxes, the floor is 2.08 m over the east furniture)
        return str(Path(REPO) / "config" / "flight_zone_3d.yaml")
    if arg != "auto":
        return arg
    p = Path(REPO) / "config" / ("flight_zone_band.yaml" if band else "flight_zone.yaml")
    return str(p) if p.exists() else ""


def room_mesh(arg):
    """The room scan in the map frame (tools/room_mesh_to_map.py), if there is one."""
    if arg != "auto":
        return arg
    p = Path.home() / "tello_ws" / "room_scan" / "room_map.obj"
    return str(p) if p.exists() else ""


def takeoff_height(markers_file, arg, band_zone=""):
    """Height to climb to after takeoff: 0.5 m under the median marker height (camera 55.6 x 43 deg: from
    2 m away it sees +-0.8 m around its own height), between 1.0 and 2.0 m. 'auto' or a number in metres.
    Band mode: the middle of the band of the zone file."""
    if arg != "auto":
        return float(arg)
    import yaml
    if band_zone:
        try:
            z = yaml.safe_load(open(band_zone, encoding="utf-8"))
            if "boxes" in z:  # 3D zone: the middle of its full height range
                z = {"z_min": min(b["z"][0] for b in z["boxes"]), "z_max": max(b["z"][1] for b in z["boxes"])}
            return round((float(z["z_min"]) + float(z["z_max"])) / 2, 2)
        except Exception:  # noqa: BLE001
            pass
    try:
        zs = sorted(float(m["z"]) for m in yaml.safe_load(open(markers_file, encoding="utf-8"))["markers"])
    except Exception:  # noqa: BLE001
        return 0.0
    # median - 0.3 m: from the back of the flight zone (~1.6 m from the wall) the markers sit in the middle of the
    # picture (at median - 0.5 they were cut at the image edges, Nov 11)
    return round(min(2.0, max(1.0, zs[len(zs) // 2] - 0.3)), 2)


def rviz_config_centred_on_markers(template, markers_file):
    """Copy of the RViz config whose camera looks at the centre of the real marker map."""
    import yaml
    try:
        ms = yaml.safe_load(open(markers_file, encoding="utf-8"))["markers"]
        cx = sum(m["x"] for m in ms) / len(ms)
        cy = sum(m["y"] for m in ms) / len(ms)
        cz = sum(m["z"] for m in ms) / len(ms)
        span = max(max(m["x"] for m in ms) - min(m["x"] for m in ms), max(m["y"] for m in ms) - min(m["y"] for m in ms))
        # look from the side the markers face (their mean normal), so their printed side is visible
        import math
        nx = sum(math.cos(math.radians(m.get("yaw_deg", 0))) for m in ms)
        ny = sum(math.sin(math.radians(m.get("yaw_deg", 0))) for m in ms)
        view_yaw = math.atan2(ny, nx) if abs(nx) + abs(ny) > 1e-3 else 3.9
    except Exception:  # noqa: BLE001
        return template
    text = open(template, encoding="utf-8").read()
    text = text.replace("Focal Point: {X: 1.5, Y: 1.5, Z: 0.8}", f"Focal Point: {{X: {cx:.2f}, Y: {cy:.2f}, Z: {cz:.2f}}}")
    text = text.replace("Distance: 6", f"Distance: {max(4.0, 1.6 * span):.1f}")
    # floor grid under the room (shifted by whole cells so its lines stay on round coordinates)
    text = text.replace("Offset: {X: 0, Y: 0, Z: 0}", f"Offset: {{X: {round(cx * 2) / 2}, Y: {round(cy * 2) / 2}, Z: 0}}")
    text = text.replace("Yaw: 3.9", f"Yaw: {view_yaw:.2f}")
    out = Path("/tmp") / "tello_real_centred.rviz"
    out.write_text(text, encoding="utf-8")
    return str(out)


def generate_launch_description():
    return LaunchDescription([
        # All nodes run on this PC. Keep ROS 2 discovery and data local (localhost + shared memory) so that
        # switching Windows to the Tello Wi-Fi (no multicast, no internet) does not cut the nodes off.
        *[SetEnvironmentVariable(k, v) for k, v in LOCAL_ROS_ENV.items()],
        DeclareLaunchArgument("mock", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("balloons", default_value="true",
                              description="tello_balloons: external-camera balloons (UDP 9870) -> /balloons + RViz"),
        DeclareLaunchArgument("record", default_value="true", description="save images, poses, telemetry in ~/tello_ws/sessions"),
        DeclareLaunchArgument("markers", default_value=os.path.join(REPO, "config", "markers.yaml")),
        DeclareLaunchArgument("band", default_value="true",
                              description="band mode (default): fly in the 1.70-2.15 m band (config/flight_zone_band.yaml), "
                                          "takeoff climbs to its middle (1.92 m); band:=false = zone 1.4-2.4 m"),
        DeclareLaunchArgument("flight_zone", default_value="auto",
                              description="obstacle-free zone YAML; auto = config/flight_zone.yaml (band: "
                                          "flight_zone_band.yaml); 3d = the L zone config/flight_zone_3d.yaml; none = no zone"),
        DeclareLaunchArgument("room_mesh", default_value="auto",
                              description="room scan OBJ in the map frame; auto = ~/tello_ws/room_scan/room_map.obj"),
        DeclareLaunchArgument("min_wall", default_value="0.7",
                              description="wall guard: no forward motion when a marker in view is closer (m); "
                                          "tello.bat hunt uses 0.4 (the hunt may fly with the cage 30 cm from the 49 wall)"),
        DeclareLaunchArgument("max_height", default_value="2.6",
                              description="ceiling guard (m above the floor): no climbing above max-0.2, descends above"),
        DeclareLaunchArgument("takeoff_height", default_value="auto",
                              description="climb to this height (m) after takeoff; auto = from the marker heights; 0 = no climb"),
        DeclareLaunchArgument("low_latency_video", default_value="false",
                              description="true = core/video_reader.py (late images dropped) instead of djitellopy's reader"),
        DeclareLaunchArgument("camera_info_file", default_value="auto",
                              description="calibration YAML; auto = config/tello_camera.yaml if it exists"),
        OpaqueFunction(function=setup),
    ])
