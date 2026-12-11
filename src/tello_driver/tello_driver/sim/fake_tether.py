"""Fake hanging balloon for the tetherball without hardware: Nix's pendulum (core/tether.py) hit by the drone.

It plays the external camera + tello_balloons: it publishes /balloons (the same JSON, with the "recent"
detections of the last 0.3 s, as tello_balloons) at ~5 Hz, detections at 4.5 Hz (the real Logitech, Dec 7)
with 1 cm of noise and 0.1 s of delay; the balloon swings with the effective gravity of an air balloon (4.1 m/s^2). The drone is a sphere of radius
0.10 m at the EKF pose (/ekf/pose, /ekf/velocity): when it touches the balloon and they approach, Nix's impulse is
applied (once per contact). This is Nix's --ros mode of src/balloon_model/balloon_model.py, extended to several
hits and to the hunt's input.

    ros2 launch tello_driver real.launch.py mock:=true balloons:=false        (fake drone)
    python3 -m tello_driver.sim.fake_tether --ros-args -p anchor:="[0.20, 2.45, 3.42]"
    ros2 run tello_driver tello_hunt --ros-args -p tether:=true ...
"""
import json
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from rclpy.node import Node
from std_msgs.msg import String

from tello_driver.core.steady import steady_timer
from tello_driver.core.model import MASS
from tello_driver.core.tether import G_AIR_BALLOON, Tether


class FakeTether(Node):
    def __init__(self):
        super().__init__("fake_tether")
        p = self.declare_parameter
        anchor = np.array(p("anchor", [0.20, 2.45, 3.42]).value, float)
        self.model = Tether(anchor, p("length", 1.75).value, radius=p("diameter", 0.30).value / 2,
                            g=p("g", G_AIR_BALLOON).value, mass=p("mass", 0.030).value)
        self.diameter = 2 * self.model.R
        push = [float(v) for v in p("push", [0.0, 0.0]).value]   # m/s: already swinging at the start (tests)
        if any(push):
            self.model.set_state(self.model.position(), np.array([push[0], push[1], 0.0]))
        self.noise = p("noise", 0.01).value
        self.rate = p("rate", 4.5).value         # detections a second (real: ~4.5)
        self.window = p("window", 0.3).value     # s of detections in each message (tello_balloons' window)
        self.delay = p("delay", 0.10).value
        self.drone_r = p("drone_radius", 0.10).value
        self.drone_m = p("drone_mass", MASS).value
        self.e = p("restitution", 0.5).value
        self.drone, self.drone_v = None, np.zeros(3)
        self.touching = False
        self.hits = 0
        self.string_min, self.string_hits, self.on_string, self.t_report = 9.0, 0, False, time.monotonic()
        self.dets = []   # (t_taken, x, y, z)
        self.t = time.monotonic()
        self.t_det = 0.0
        self.create_subscription(PoseWithCovarianceStamped, "/ekf/pose", self.on_pose, 10)
        self.create_subscription(TwistStamped, "/ekf/velocity", self.on_vel, 10)
        self.pub = self.create_publisher(String, "/balloons", 10)
        steady_timer(self, 0.01, self.step)
        steady_timer(self, 0.21, self.publish)
        b = self.model.position()
        self.get_logger().info(f"FAKE hanging balloon at ({b[0]:+.2f}, {b[1]:+.2f}, {b[2]:.2f}), string "
                               f"{self.model.L:.2f} m from ({anchor[0]:+.2f}, {anchor[1]:+.2f}, {anchor[2]:.2f})")

    def on_pose(self, m):
        q = m.pose.pose.position
        self.drone = np.array([q.x, q.y, q.z])

    def on_vel(self, m):
        v = m.twist.linear
        self.drone_v = np.array([v.x, v.y, v.z])

    def step(self):
        now = time.monotonic()
        dt, self.t = min(now - self.t, 0.05), now
        self.model.step(dt)
        b = self.model.position()
        if self.drone is not None:
            d = b - self.drone
            n = float(np.linalg.norm(d))
            touch = 1e-6 < n < self.model.R + self.drone_r
            if touch and not self.touching and self.model.collide(self.drone_v, d / n, self.drone_m, self.e):
                self.hits += 1
                v = self.model.v
                self.get_logger().info(f"HIT {self.hits}: drone at {np.linalg.norm(self.drone_v):.2f} m/s, balloon "
                                       f"now at {np.linalg.norm(v):.2f} m/s, contact {np.degrees(np.arcsin(d[2] / n)):+.0f} "
                                       f"deg from horizontal, balloon vz {v[2]:+.2f} m/s")
            self.touching = touch
            # the string: from the anchor to the top of the balloon (tests: the drone must never touch it)
            top = b + self.model.R * (self.model.anchor - b) / np.linalg.norm(self.model.anchor - b)
            seg = self.model.anchor - top
            k = float(np.clip(np.dot(self.drone - top, seg) / np.dot(seg, seg), 0.0, 1.0))
            ds = float(np.linalg.norm(self.drone - (top + k * seg)))
            self.string_min = min(self.string_min, ds)
            on = ds < self.drone_r
            if on and not self.on_string:
                self.string_hits += 1
                self.get_logger().warn(f"STRING TOUCHED ({self.string_hits}): drone at ({self.drone[0]:+.2f}, "
                                       f"{self.drone[1]:+.2f}, {self.drone[2]:.2f}), {ds * 100:.0f} cm from the string")
            self.on_string = on
            if now - self.t_report > 10.0:
                self.t_report = now
                self.get_logger().info(f"closest to the string so far: {self.string_min * 100:.0f} cm "
                                       f"({self.string_hits} touches), {self.hits} hits")
        if now - self.t_det >= 1 / self.rate:
            self.t_det = now
            self.dets.append((now, *(b + np.random.normal(0, self.noise, 3))))
        self.dets = [e for e in self.dets if now - e[0] < 1.0]

    def publish(self):
        now = time.monotonic()
        seen = [e for e in self.dets if now - e[0] >= self.delay and now - e[0] < self.delay + self.window]
        if not seen:
            return
        P = np.median(np.array([e[1:] for e in seen]), axis=0)
        red = {"x": round(float(P[0]), 3), "y": round(float(P[1]), 3), "z": round(float(P[2]), 3),
               "age": round(now - seen[-1][0] - self.delay, 2), "n": len(seen), "stale": False,
               "recent": [[round(now - e[0] - self.delay, 3), *(round(float(v), 3) for v in e[1:])] for e in seen]}
        self.pub.publish(String(data=json.dumps({"red": red, "diameter": self.diameter, "t_steady": round(now, 3)})))


def main():
    rclpy.init()
    n = FakeTether()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
