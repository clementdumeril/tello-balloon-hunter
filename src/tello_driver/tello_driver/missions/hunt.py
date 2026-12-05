"""Balloon hunt: the drone holds its position facing the marker 39 wall; when the external camera sees the RED
balloon, it flies straight through it, comes back just before it, then back to its hold point.

    tello.bat hunt                                            (Windows: Logitech detection + ROS + RViz)
    ros2 run tello_driver tello_hunt                          (WSL, "Tello commands" window; you stay next to it)
    ros2 run tello_driver tello_hunt --ros-args -p v_max:=1.0 -p repeat:=false -p standby_z:=1.6

ANY KEY = stop and land. Ctrl+C = land. The driver's guards (zone, ceiling, wall, no camera) always apply.

The flight (Dec 1, as the team asked after the flight where the drone took off on a frozen video and drifted):
0. ON THE PAD (marker 48 on the floor, config/home.yaml), facing the marker 46 wall (x = -1.25).
1. TAKEOFF AND CLIMB to `standby_z` = 1.50 m (tello.bat: takeoff_height:=1.5), the start point is measured on the
   46 wall markers (rows at 1.5 and 1.95 m, 1.75 m away).
2. FORWARD `standby_forward` = 0.20 m towards the 46 wall, same heading: the HOLD POINT, pad + 20 cm.
3. TURN LEFT to `face_yaw_deg` (-90: the camera on the y = 0 wall, markers 49, 39, 21, 12, 11), holding the height.
   From then on the heading never changes (Nov 19: turns made the drone sink and lose its markers): every move is a
   pure translation and the camera always sees the same wall.
4. HOLD there (the tracking controller on a zero-length trajectory: P + I on the EKF position), `wait_timeout` s
   at most without a balloon, then back above the pad and land.
MARKERS LOST, in any phase: `lost_search` s of search around the wall heading, then the drone flies back BLIND above
the pad at the hold height (from its last known position, at the driver's blind speed, heading from the IMU, height
from the Tello's altimeter): the 1 m3 above the pad is free. There it turns slowly until it sees markers again and
goes back to the hold point; nothing after `hunt_lost_timeout` s: it lands, on the pad.
5. TRIGGER. The red balloon (/balloons, external camera) must be fresh, stable for `confirm` s (spread < 15 cm),
   within reach (centre at most `z_reach` from the flight band, a free point close enough to touch it) and the blue
   balloon, if known, not within `blue_clear` of the line. Otherwise the drone keeps holding and says why every 3 s.
6. DASH. Stop, re-read the balloon, one minimum-jerk trajectory (v_max, a_max) aimed `through` m BEYOND its centre
   (the cage touches it while still fast), same heading. Model feedforward per body axis (forward 0.66, left 0.83)
   + P on the EKF; if the pose is lost the reference freezes and the drone hovers (reported as "blind").
7. BACK BEFORE THE BALLOON: back along the same line to `before` m before the balloon centre (on the side it came
   from), hover `hold` s there (the external camera says whether the balloon moved = hit), then back to the hold
   point to wait for the next balloon (repeat:=false: back above the pad and land).
"""
import csv
import json
import math
import time

import numpy as np
from std_msgs.msg import String

from tello_driver.core import model as M
from tello_driver.core.zone import clearance
from tello_driver.missions.base import RATE, Abort, run, wrap
from tello_driver.missions.strike import Strike
from tello_driver.missions.trajectory import Quintic, check

CAGE_R = 0.10      # m: Tello cage radius


class Hunt(Strike):
    NODE_NAME = "tello_hunt"
    PREFIX = "hunt"
    MOVE_TO_ZONE_CENTRE = False   # the hold point is defined from the pad, not the middle of the zone

    def __init__(self):
        super().__init__()
        p = self.declare_parameter
        from tello_driver.core.home import load_home
        self.pad = load_home(self.get_parameter("home_file").value)   # marker 48 on the floor: x, y, yaw_deg
        self.lost_max = p("hunt_lost_timeout", 40.0).value    # s without markers (search + flight to the pad): land
        self.lost_search = p("lost_search", 3.0).value        # s searching on the spot before flying back to the pad
        self.blind_u = p("blind_command", 0.15).value         # m/s command without a pose (driver blind_speed 0.15)
        self.blind = None                                     # the current blind return (one per loss)
        self.face = math.radians(p("face_yaw_deg", -90.0).value)  # heading kept all along: the marker 39 wall
        self.balloon_r = p("diameter", 0.20).value / 2.0          # contact when centres < CAGE_R + balloon_r
        # (replaced by the diameter the external camera assumes, sent in /balloons: one value for both)
        self.wait_timeout = p("wait_timeout", 180.0).value      # s holding without a red balloon: land
        self.confirm = p("confirm", 1.0).value                   # s the red balloon must be stable
        self.through = p("through", 0.25).value                  # m aimed beyond the balloon centre
        self.before = p("before", 0.5).value                     # m before the balloon centre, after the hit
        self.hold = p("hold", 2.0).value                         # s hovering there
        self.z_reach_p = p("z_reach", -1.0).value  # balloon centre this far from the band: reachable (< 0: from contact)
        self.blue_clear = p("blue_clear", 0.5).value
        self.repeat = p("repeat", True).value                    # after a hit: back to the hold point, wait again
        # where the drone waits: the pad + `standby_forward` m in the direction it faces on the pad (the 46 wall), at
        # `standby_z`; standby_x / standby_y (> -50) give it by hand instead
        z = min(max(p("standby_z", 1.50).value, self.z_lim[0]), self.z_lim[1] - 0.05)
        sx, sy = p("standby_x", -99.0).value, p("standby_y", -99.0).value
        fwd = p("standby_forward", 0.20).value
        if sx > -50:
            self.standby = np.array([sx, sy, z])
        elif self.pad is not None:
            a = math.radians(self.pad["yaw_deg"])
            self.standby = np.array([self.pad["x"] + fwd * math.cos(a), self.pad["y"] + fwd * math.sin(a), z])
        else:
            self.standby = None
        # vertical: only the markers well inside the image count (the ones near the top/bottom edge are often missed)
        self.hfov, self.vfov = math.radians(p("cam_hfov_deg", 60.0).value), math.radians(p("cam_vfov_deg", 30.0).value)
        self.see_max = p("see_max", 3.5).value                   # m: markers farther than that are not detected
        self.hold_z = None                                       # height held during the turn
        self.faced = False                                       # True once turned to `face`: searches keep it
        self.K_body = (M.K_X, M.K_Y)
        self.red, self.blue = [], None                           # red: [(t, x, y, z)] fresh detections
        self.create_subscription(String, "/balloons", self.on_balloons, 10)
        self._why, self._why_t = "", 0.0
        self._ready_t, self._ready = 0.0, False
        self.hunts = []
        self.hit_at = None   # where the last HIT balloon was: the same balloon still there is not attacked again

    # ---------------------------------------------------------------- balloons
    def on_balloons(self, m):
        try:
            b = json.loads(m.data)
        except ValueError:
            return
        now = time.monotonic()
        d = b.get("diameter")
        if d and abs(d / 2.0 - self.balloon_r) > 0.005:
            self.say(f"  balloon diameter {d:.2f} m (from the external camera, its --diameter)")
            self.balloon_r = d / 2.0
        r = b.get("red")
        if r and not r.get("stale") and r.get("age", 9) < 0.5:
            self.red.append((now, r["x"], r["y"], r["z"]))
        self.red = [e for e in self.red if now - e[0] < self.confirm + 0.5]
        if b.get("blue"):
            self.blue = np.array([b["blue"]["x"], b["blue"]["y"], b["blue"]["z"]])

    def red_stable(self):
        """Median red position if it was seen steadily for `confirm` s and did not move, else None."""
        now = time.monotonic()
        h = [e for e in self.red if now - e[0] < self.confirm]
        if len(h) < 0.7 * 10 * self.confirm or now - h[-1][0] > 0.3 or h[0][0] > now - 0.8 * self.confirm:
            return None
        P = np.array([e[1:] for e in h])
        c = np.median(P, axis=0)
        return c if np.max(np.linalg.norm(P - c, axis=1)) < 0.15 else None

    def red_now(self):
        h = [e for e in self.red if time.monotonic() - e[0] < 0.5]
        return np.median(np.array([e[1:] for e in h]), axis=0) if len(h) >= 3 else None

    def wait_reason(self, text):
        if text != self._why or time.monotonic() - self._why_t > 3.0:
            self.say(f"  red balloon: {text}")
            self._why, self._why_t = text, time.monotonic()

    def z_reach(self):
        """How far above/below the band the balloon centre may be: the drone, held in the band, still touches it
        (centres closer than CAGE_R + balloon_r) with 5 cm left for the tracking error. 0.15 m for 20 cm."""
        return self.z_reach_p if self.z_reach_p >= 0 else CAGE_R + self.balloon_r - 0.05

    def search_yaw(self):
        """Markers lost: search around the fixed heading (its markers), not the takeoff heading."""
        return self.face if self.faced else self.p0[3]

    # ---------------------------------------------------------------- what the Tello camera sees
    def visible(self, p, yaw):
        """(number of markers the camera sees from p with heading yaw, distance of the nearest one)."""
        n, near = 0, 9.0
        for m in self.markers.values():
            v = m.t - p
            d = float(np.linalg.norm(v))
            if d < 0.2 or d > self.see_max:
                continue
            if abs(wrap(math.atan2(v[1], v[0]) - yaw)) > self.hfov / 2:
                continue
            if abs(math.atan2(v[2], math.hypot(v[0], v[1]))) > self.vfov / 2:
                continue
            if float(np.dot(m.R[:, 2], -v / d)) < 0.5:  # seen at more than 60 deg from its front: not detected
                continue
            n += 1
            near = min(near, d)
        return n, near

    # ---------------------------------------------------------------- planning
    def plan_dash(self, start, B):
        """Trajectory from start through the balloon centre B (to `through` m beyond, shortened until it is safe);
        (traj, end, direction) or (None, reason, None). The duration uses the drone's gain in the direction of
        the dash relative to the fixed heading (sideways 0.83 is faster than forward 0.66)."""
        zt = min(max(B[2], self.z_lim[0]), self.z_lim[1])
        reach = self.z_reach()
        if abs(B[2] - zt) > reach:
            return None, f"centre at {B[2]:.2f} m, the drone flies {self.z_lim[0]:.2f}-{self.z_lim[1]:.2f} m: " \
                         f"put it between {self.z_lim[0] - reach + 0.03:.2f} and {self.z_lim[1] + reach - 0.03:.2f} m", None
        u = np.array([B[0] - start[0], B[1] - start[1], 0.0])
        if np.linalg.norm(u) < 0.05:
            u = np.array([math.cos(self.face), math.sin(self.face), 0.0])
        u /= np.linalg.norm(u)
        Bt = np.array([B[0], B[1], zt])
        if self.blue is not None:
            a, b = start[:2], Bt[:2]
            s = np.clip(np.dot(self.blue[:2] - a, b - a) / max(np.dot(b - a, b - a), 1e-6), 0, 1)
            if np.linalg.norm(a + s * (b - a) - self.blue[:2]) < self.blue_clear:
                return None, "the blue balloon is on the way", None
        kw = self.qkw()
        phi = math.atan2(u[1], u[0]) - self.face  # direction of the dash in the body frame
        kw["K"] = 1.0 / math.hypot(math.cos(phi) / self.K_body[0], math.sin(phi) / self.K_body[1])
        for k in range(int((self.through + 0.25) / 0.05) + 1):
            beyond = self.through - 0.05 * k
            if beyond < -(CAGE_R + self.balloon_r - 0.04):
                break
            end = Bt + beyond * u
            traj = Quintic(start, end, self.v_max, self.a_max, **kw)
            if check(traj, self.zone, clearance, self.z_lim) is None:
                return traj, end, u
        return None, f"at ({B[0]:+.2f}, {B[1]:+.2f}): too close to an obstacle / outside the flight zone", None

    def qkw(self):
        return {"u_max": self.u_max, "tau": self.tau, "K": min(self.K_body)}

    # ---------------------------------------------------------------- waiting in front of the wall
    def red_ready(self):
        """Balloon stable and reachable? Evaluated at most 5 times a second (it plans a trajectory)."""
        if time.monotonic() - self._ready_t < 0.2:
            return self._ready
        self._ready_t = time.monotonic()
        self._ready = False
        B = self.red_stable()
        if B is not None and self.hit_at is not None and np.linalg.norm(B - self.hit_at) < 0.3:
            self.wait_reason("the balloon just hit is still there (not attacked again: move it or put a new one)")
            return False
        if B is not None:
            self.hit_at = None   # another balloon (or this one moved): fair game
            traj, why, _ = self.plan_dash(self.here(), B)
            if traj is None:
                self.wait_reason(why)
            else:
                self._ready = True
        return self._ready

    def forward_to_hold(self):
        """Step 2: from the start point straight to the hold point (pad + 20 cm towards the 46 wall), keeping the
        heading the drone had on the pad, at the hold height."""
        self.hold_z = self.standby[2]
        here = self.here()
        self.say(f"Forward {np.linalg.norm(self.standby[:2] - here[:2]):.2f} m to the hold point "
                 f"({self.standby[0]:+.2f}, {self.standby[1]:+.2f}, {self.standby[2]:.2f}) m, heading "
                 f"{math.degrees(self.p0[3]):.0f} deg (towards the marker 46 wall)")
        self.track(Quintic(here, self.standby, 0.3, 0.6, **self.qkw()), self.p0[3], "forward", settle=1.0, tol=0.08)

    def face_wall(self):
        """Step 3, the one turn of the flight: to the fixed heading (left, towards the marker 39 wall), holding
        the height."""
        self.hold_z = self.standby[2]
        e = math.degrees(wrap(self.face - self.pose[4]))
        self.say(f"Turning {e:+.0f} deg ({'left' if e > 0 else 'right'}) to face the marker 39 wall "
                 f"(heading {math.degrees(self.face):.0f}) at {self.standby[2]:.2f} m")
        self.turn_to(self.face, timeout=8.0)
        self.faced = True

    def wait_for_red(self):
        """Hold the hold point, camera on the 39 wall, until the red balloon is ready (True) or `wait_timeout` s
        (False). Holding = the tracking controller on a zero-length trajectory, 2 s at a time; away from it (after
        an attack, or a blind return to the pad): a trajectory back to it first."""
        problem = check(Quintic(self.standby, self.standby), self.zone, clearance, self.z_lim)
        if problem:  # every hold would be refused (track returns at once): stop here, do not spin
            raise Abort(f"hold point ({self.standby[0]:+.2f}, {self.standby[1]:+.2f}) not flyable: {problem}")
        n = self.visible(self.standby, self.face)[0]
        self.say(f"Holding at ({self.standby[0]:+.2f}, {self.standby[1]:+.2f}, {self.standby[2]:.2f}) m facing the "
                 f"marker 39 wall, ~{n} markers in view. Waiting for the red balloon (external camera).")
        t0 = time.monotonic()
        while time.monotonic() - t0 < self.wait_timeout:
            if self.red_ready():
                return True
            if self.pose_age() < 0.6 and np.linalg.norm(self.here() - self.standby) > 0.15:
                self.track(Quintic(self.here(), self.standby, 0.3, 0.6, **self.qkw()), self.face, "to-hold",
                           settle=1.0, tol=0.08, stop=self.red_ready)
            else:
                self.track(Quintic(self.standby, self.standby, **self.qkw()), self.face, "hold",
                           settle=2.0, tol=0.0, stop=self.red_ready)
        self.say(f"No red balloon in {self.wait_timeout:.0f} s.")
        return False

    # ---------------------------------------------------------------- markers lost
    def lost_step(self):
        """One command while the markers are lost (EKF pose older than 0.6 s), whatever the phase:
        1. the first `lost_search` s: hover, sweeping +-40 deg around the wall heading;
        2. then back BLIND above the pad, at the hold height: a straight line from the last known position, at the
           driver's blind speed, heading from the IMU, height from the Tello's altimeter (h, cm above the takeoff
           point = the floor). The current trajectory is dropped (self.abandon): once the markers are back the
           mission goes on from where the drone is (back to the hold point);
        3. above the pad (estimated): turn slowly on the spot until markers come into view.
        safety() lands after `hunt_lost_timeout` s without markers: then on the pad."""
        age = self.pose_age()
        h = self.tel.get("h")
        z_hold = self.hold_z if self.hold_z is not None else (self.standby[2] if self.standby is not None else 1.5)
        cz = max(-0.3, min(0.3, 0.8 * (z_hold - h / 100.0))) if isinstance(h, (int, float)) and h > 20 else 0.0
        if age < self.lost_search or self.pad is None or self.pose is None:
            self.search_heading(self.search_yaw())
            return
        if self.blind is None or self.blind["t_pose"] != self.pose[0]:   # a new loss: plan the way back
            p = np.array(self.pose[1:3])
            d = np.array([self.pad["x"], self.pad["y"]]) - p
            self.blind = {"t_pose": self.pose[0], "t0": time.monotonic(), "d": d, "there": False}
            self.abandon = True
            self.say(f"  markers lost for {age:.0f} s: flying back BLIND above the pad, {np.linalg.norm(d):.2f} m from "
                     f"the last known position ({p[0]:+.2f}, {p[1]:+.2f}), at {z_hold:.2f} m")
        yaw = self.yaw_estimate()
        if yaw is None:
            self.send(cz=cz, blind=True)
            return
        d = self.blind["d"]
        dist = float(np.linalg.norm(d))
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = (c * d[0] + s * d[1]) / max(dist, 1e-6), (-s * d[0] + c * d[1]) / max(dist, 1e-6)
        k = 1.0 / math.hypot(bx / self.K_body[0], by / self.K_body[1])   # real speed / command in that direction
        T = dist / (self.blind_u * k)
        cw = max(-0.3, min(0.3, 0.8 * wrap(self.search_yaw() - yaw)))   # keep the wall heading on the way
        if time.monotonic() - self.blind["t0"] < T and dist > 0.05:
            self.send(self.blind_u * bx, self.blind_u * by, cz, cw, blind=True)
            return
        if not self.blind["there"]:
            self.blind["there"] = True
            self.say("  above the pad (estimated): turning slowly to find the markers")
        self.send(cz=cz, cw=0.35, blind=True)

    def search_until_found(self, base_yaw, timeout=None):
        """run()'s search (markers lost outside a trajectory): the same as in track()."""
        t0 = time.monotonic()
        while self.pose_age() > 0.3:
            self.safety()
            self.lost_step()
            self.spin(1.0 / RATE)
            if timeout and time.monotonic() - t0 > timeout:
                return False
        return True

    def turn_to(self, yaw_t, timeout=6.0):
        """Turn in place HOLDING THE HEIGHT (Nov 19: a plain yaw command let the drone sink 1.79 -> 1.59 m) and
        slowly enough (0.6) for the markers to stay detected while the image sweeps."""
        def step():
            fresh = self.pose_age() <= 0.6
            yaw = self.pose[4] if fresh else self.yaw_estimate()
            if yaw is None:
                self.send()
                return None
            cz = 0.0
            if fresh and self.hold_z is not None:
                cz = max(-0.4, min(0.4, 1.5 * (self.hold_z - self.pose[3])))
            e = wrap(yaw_t - yaw)
            if abs(e) < math.radians(6):
                self.send(cz=cz)
                return False
            self.send(cz=cz, cw=max(-0.6, min(0.6, 1.2 * e)), blind=True)
            return None
        self.run(timeout, step, search_on_loss=False)

    # ---------------------------------------------------------------- attack
    def attack(self):
        """True when a dash was flown."""
        t_seen = time.monotonic()
        B = self.red_stable()
        if B is None:
            return False
        self.run(0.2, lambda: self.send())  # stop the hold
        B2 = self.red_now()                   # aim at where the balloon is NOW (if it moved a little)
        if B2 is not None and 0.03 < np.linalg.norm(B2 - B) < 0.4:
            B = B2
        start = self.here()
        traj, end, u = self.plan_dash(start, B)
        if traj is None:
            self.say(f"  cannot attack: {end}")
            return False
        self.say(f"RED BALLOON at ({B[0]:+.2f}, {B[1]:+.2f}, {B[2]:.2f}) m: dash {traj.d:.2f} m in {traj.T:.1f} s, "
                 f"same heading ({self.visible(start, self.face)[0]} markers in view)")
        t_dash = time.monotonic()
        r = self.track(traj, self.face, "dash", settle=0.4, tol=0.15)
        closest = self.closest_to(B, t_dash)
        # back along the same line to `before` m before the balloon centre (the side it came from)
        zt = end[2]
        back = np.array([B[0], B[1], zt]) - self.before * u
        if not self.roomy(back[0], back[1], 0.0):
            back = start
        self.track(Quintic(self.here(), back, 0.5, 0.6, **self.qkw()), self.face, "back", settle=0.5, tol=0.12)
        self.run(self.hold, lambda: self.send())
        moved = None
        after = self.red_now()
        if after is not None:
            moved = float(np.linalg.norm(after - B))
        contact = CAGE_R + self.balloon_r
        hit = closest < contact + 0.03 or (moved is not None and moved > 0.10)
        res = {"t_react": t_dash - t_seen, "t_dash": r["elapsed"] if r else float("nan"),
               "closest": closest, "blind": r["frozen"] if r else float("nan"), "moved": moved,
               "rms": r["rms"] if r else float("nan"), "hit": hit, "B": B}
        self.hunts.append(res)
        self.hit_at = B if hit else None
        self.say(f"  {'HIT' if hit else 'MISSED'}: closest approach {closest * 100:.0f} cm from the balloon centre "
                 f"(contact below ~{contact * 100:.0f} cm), dash {res['t_dash']:.1f} s, "
                 f"{res['t_react']:.1f} s from detection to dash, blind {res['blind']:.1f} s, "
                 f"balloon moved {'?' if moved is None else f'{moved * 100:.0f} cm'}; now {self.before:.1f} m before it")
        return True

    def closest_to(self, B, t0):
        self.log_f.flush()
        best = 9.0
        with open(self.out / "tracking.csv") as f:
            for r in csv.DictReader(f):
                if float(r["t_steady"]) >= t0:
                    best = min(best, math.dist((float(r["x"]), float(r["y"]), float(r["z"])), B))
        return best

    # ---------------------------------------------------------------- mission
    def main(self):
        self.prepare()
        if not self.zone:
            raise Abort("no flight zone (config/flight_zone_band.yaml): the hunt needs the free space")
        if self.standby is None:
            raise Abort("takeoff pad unknown (config/home.yaml, tools/set_home.py): no hold point")
        self.forward_to_hold()
        self.face_wall()
        while self.wait_for_red():
            if self.attack() and not self.repeat:   # an attack refused at the last moment: hold on
                break
        self.summary()
        self.return_home()
        self.say("Done: landing.")

    def summary(self):
        if not self.hunts:
            return
        lines = ["hit,closest_cm,react_s,dash_s,blind_s,moved_cm,rms_cm,x,y,z"]
        for h in self.hunts:
            mv = "" if h["moved"] is None else f"{h['moved'] * 100:.0f}"
            lines.append(f"{int(h['hit'])},{h['closest'] * 100:.0f},{h['t_react']:.2f},{h['t_dash']:.2f},"
                         f"{h['blind']:.2f},{mv},{h['rms'] * 100:.0f},{h['B'][0]:.2f},{h['B'][1]:.2f},{h['B'][2]:.2f}")
        (self.out / "hunts.csv").write_text("\n".join(lines) + "\n")
        self.say("Hunts:\n  " + "\n  ".join(lines))


def main():
    run(Hunt)


if __name__ == "__main__":
    main()
