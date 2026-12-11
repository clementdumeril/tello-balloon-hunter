"""Fast moves with planned trajectories: the balloon attack, rehearsed on markers.

    ros2 launch tello_driver real.launch.py          (terminal 1)
    ros2 run tello_driver tello_strike                (terminal 2; no teleop; you stay next to the drone)
    ros2 run tello_driver tello_strike --ros-args -p mode:=patrol -p v_max:=0.6

Patrol: quick left-right legs across the safe zone, facing the marker wall (the patroller of the final demo).
Strike: for each target marker (stand-in for a balloon): face it, dash to `strike_distance` in front of it,
stop, retreat. Each move is a minimum-jerk trajectory (quintic) planned with v_max / a_max and checked against
the free space of the room scan BEFORE flying it. It is tracked with the identified model as feedforward
(u = (v_d + tau a_d) / K, taken L_u ahead to cover the command delay) plus feedback on the EKF position.
Prints and saves the tracking error, the time to target and the closest approach.

SAFETY: ANY KEY = stop and land. Ctrl+C = land. Landing if the drone leaves the free space, if no marker is seen
for 15 s, or on low battery. The driver's guards (zone, ceiling, wall ahead from the marker size) always apply.
"""
import csv
import math
import os
import time
from pathlib import Path

import numpy as np
from aruco_localization.marker_map import load_marker_map
from geometry_msgs.msg import TwistStamped, Vector3Stamped

from tello_driver.core.zone import clearance
from tello_driver.missions.base import RATE, Abort, Mission, run, wrap
from tello_driver.missions.trajectory import Quintic, check

REPO = os.environ.get("TELLO_REPO", str(Path.home() / "tello_ws/src/tello-balloon-hunter"))
KD_DEFAULT = 0.5   # braking gain, chosen in a closed-loop simulation over 5 drone responses (see track())


class Strike(Mission):
    NODE_NAME = "tello_strike"
    PREFIX = "strike"
    MOVE_TO_ZONE_CENTRE = True
    POSE_TOPIC = "/ekf/pose"
    V_MAX = 0.8   # default v_max (m/s); the hunt flies slower (Hunt.V_MAX)

    def __init__(self):
        super().__init__()
        p = self.declare_parameter
        self.mode = [m.strip() for m in p("mode", "patrol,strike").value.split(",") if m.strip()]
        self.targets = [int(v) for v in p("targets", "6,10,5").value.split(",") if v.strip()]
        self.legs = int(p("legs", 4).value)
        self.v_max, self.a_max = p("v_max", self.V_MAX).value, p("a_max", 1.0).value
        self.u_max = p("u_max", 0.9).value  # command limit used by the planner (driver max_rc 80 ~ 1.0 m/s)
        self.kp, self.kp_z, self.kp_yaw = p("kp", 0.8).value, p("kp_z", 0.8).value, p("kp_yaw", 1.0).value
        from tello_driver.core import model as M  # identified model (model.py); one K: the mean of forward and left
        self.K, self.tau, self.L_u = p("model_K", M.K_MEAN).value, p("model_tau", M.TAU_XY).value, p("model_L_u", M.L_U).value
        self.K_body = None  # (K forward, K left): per-axis feedforward (the hunt); None: one K (strike as tested)
        # integral: what the drift compensation below leaves. Dec 7: ki 0.1 and a 0.15 cap could not hold against a
        # steady 0.2 m/s drift (the drone sat 30-37 cm from the hold point): back to 0.3, cap 0.3
        self.ki = p("ki", 0.3).value
        self.i_max = p("i_max", 0.3).value
        self.integ = np.zeros(2)
        # drift compensation: the EKF learns the drift d (the Tello moves on its own, 0.2 m/s on Dec 7) and the
        # command cancels it, u = (v_d - d) / K, as the driver's hold does. Without it P alone leaves e = d / (K kp)
        self.drift_ff = p("drift_ff", True).value
        self.drift = None  # (monotonic t, dx, dy) from /ekf/drift, map frame
        self.create_subscription(Vector3Stamped, "/ekf/drift",
                                 lambda m: setattr(self, "drift", (time.monotonic(), m.vector.x, m.vector.y)), 10)
        # braking (D) on the EKF velocity: kd (v_d - v). Damps the hold oscillation (Dec 5: +-0.4 m every ~6 s when
        # the drone answers stronger / slower than the model). The measured velocity, not a derivative of the error.
        self.kd = p("kd", KD_DEFAULT).value
        self.vel = None  # (monotonic t, vx, vy, vz) from /ekf/velocity, map frame
        self.create_subscription(TwistStamped, "/ekf/velocity", lambda m: setattr(
            self, "vel", (time.monotonic(), m.twist.linear.x, m.twist.linear.y, m.twist.linear.z)), 10)
        # spin guard: heading this far from the one asked (a balloon hit spun the drone 56 deg on Dec 7 14:20, the
        # trajectory kept pushing on a wrong estimate and the drone left the zone): stop the trajectory, turn back
        self.spin_max = math.radians(p("spin_max_deg", 35.0).value)
        # vertical: the Tello ignores |uz| < ~0.12 and above it climbs ~0.5 m/s per unit of command, not the 0.9
        # of model.py (Dec 7 flights: 13:54, and the 14:52 climbs: +0.12 m/s at 0.32, -0.15 m/s at -0.34).
        # vz_inverse (the hunt): v = planned vertical speed + kvz * height error, then u = sign(v) (uz_dead + |v| /
        # vz_gain), 0 when |v| < vz_db (no braking term).
        # Otherwise (strike, patrol) the old law: uz = clip(vff + kp_z ez, +-0.4).
        self.uz_max, self.uz_climb = 0.4, p("uz_climb", 0.7).value
        self.uz_dead, self.vz_gain = p("uz_dead", 0.12).value, p("vz_gain", 0.5).value
        self.kpz_s = p("kpz_s", 1.2).value   # (old vz_inverse law, unused)
        # vz_inverse law (Dec 7 19:14): desired vertical speed = planned + kvz * height error (1/s), sent through
        # the inverted model; |desired| < vz_db m/s: command 0 (~3 cm of error at rest, the Tello's own hold)
        self.kvz, self.vz_db = p("kvz", 0.7).value, p("vz_db", 0.02).value
        self.vz_inverse = False
        self.strike_d, self.retreat_d = p("strike_distance", 0.9).value, p("retreat_distance", 1.6).value
        self.z_lim = self.band_z or (1.2, 2.1)
        # flight height: the middle of the band in band mode (0 = auto)
        self.z_fly = p("height", 0.0).value or (sum(self.band_z) / 2 if self.band_z else 2.0)
        _, self.markers = load_marker_map(p("markers_file", os.path.join(REPO, "config", "markers.yaml")).value)
        self.lost_max = p("strike_lost_timeout", 15.0).value
        self.box = 99.0  # no box around the start point: the free space of the room scan is the limit
        self.log_f = open(self.out / "tracking.csv", "w", newline="")
        self.log = csv.writer(self.log_f)
        self.log.writerow(["t", "phase", "xd", "yd", "zd", "x", "y", "z", "vxd", "vyd", "t_steady"])
        self.results = []

    # ---------------------------------------------------------------- tracking
    def track(self, traj, yaw_t, phase, settle=2.0, tol=0.12, stop=None, climb=False, ztol=None, zlead=0.0,
              govern=None, v_cap=None):
        """Follow the trajectory: feedforward from the model (minus the drift the EKF learnt) + PID on the EKF (P and
        I on the position, D = braking on the EKF velocity). The reference is frozen
        while the pose is not trusted (markers lost), and the drone hovers. stop(): True ends it at once.
        climb: stronger vertical command (uz_climb, dead zone uz_dead). ztol: also wait for |z error| < ztol.
        zlead (s): the height reference runs that much ahead of x, y (the Tello climbs ~1 s late: without it a dash
        that climbs reached the balloon 15-25 cm too low in the simulation).
        Spin guard: heading more than spin_max from yaw_t (knocked by a balloon): hover and turn back, then the
        trajectory is dropped (the caller re-plans from where the drone really is).
        govern (e0, e1, max_delay): the reference slows down while the drone lags behind it (horizontal error e: full
        speed below e0, stopped at e0 + e1), max_delay s in all. Dec 7 22:58: the Tello stood still 0.9 s, the
        reference ran on, then the catch-up launched it at ~0.8 m/s instead of 0.6. self.track_t: reference time.
        v_cap (m/s): above that measured speed (EKF), the command along the motion is cut to what holds 2 v_cap - v
        (model gain K): the catch-up of a lagging drone cannot push it faster. Dec 8: tetherball hits at 0.66-0.81
        m/s with v_max 0.6 (the PID adds to the feedforward, the command limit 1.3 v_max is ~1.8 v_max of speed),
        the drone spun 36-56 deg at each hit and lost its markers after the 4th."""
        problem = check(traj, self.zone, clearance, self.z_lim) or self.extra_check(traj)
        self.refused = problem
        if problem:
            last = getattr(self, "_refused", ("", 0.0))
            if last[0] != problem or time.monotonic() - last[1] > 5.0:   # the same refusal: once every 5 s
                self.say(f"  {phase}: trajectory refused ({problem}), skipped")
                self._refused = (problem, time.monotonic())
            return None
        t0 = time.monotonic()
        frozen = 0.0
        gdelay = 0.0   # s the reference was slowed down (govern)
        self.track_t = 0.0
        errs = []
        state = {"done": False}
        spun = [False]
        self.abandon = False

        def step():
            nonlocal frozen, gdelay
            now = time.monotonic()
            if stop is not None and stop():
                return False
            if self.pose_age() > 0.6:
                frozen += 1.0 / RATE  # pause the reference until the markers come back
                self.lost_step()
                return None
            if self.abandon:  # the drone flew elsewhere while the markers were lost (the hunt: back to the pad)
                return False
            yerr = wrap(yaw_t - self.pose[4])
            if abs(yerr) > self.spin_max and not spun[0]:
                spun[0] = True
                self.say(f"  {phase}: heading {math.degrees(yerr):+.0f} deg off (knocked?): stop, turn back, re-plan")
            if spun[0]:
                if abs(yerr) < math.radians(12):
                    self.send()
                    return False
                frozen += 1.0 / RATE
                # no translation: the Tello's own hover brakes (the estimate may be wrong right after a knock)
                self.send(cw=max(-0.9, min(0.9, 1.2 * yerr)), blind=True)
                return None
            t = now - t0 - frozen - gdelay
            if govern is not None and 0.0 < t < traj.T and gdelay < govern[2]:
                pnow = traj.at(t)[0]
                lag = math.hypot(pnow[0] - self.pose[1], pnow[1] - self.pose[2])
                slow = min(1.0, max(0.0, (lag - govern[0]) / govern[1]))   # 0: full speed, 1: the reference waits
                gdelay += slow / RATE
                t -= slow / RATE
            self.track_t = t
            pd, vd, _ = traj.at(t)
            _, vff, aff = traj.at(t + self.L_u)
            if zlead > 0:   # the height runs ahead of x, y (same profile, earlier)
                pz, vz_l, _ = traj.at(min(t + zlead, traj.T))
                pd, vff = np.array([pd[0], pd[1], pz[2]]), np.array([vff[0], vff[1], vz_l[2]])
            _, x, y, z, yaw = self.pose
            ex, ey, ez = pd[0] - x, pd[1] - y, pd[2] - z
            if abs(ex) < 0.3 and abs(ey) < 0.3:
                self.integ = np.clip(self.integ + self.ki * np.array([ex, ey]) / RATE, -self.i_max, self.i_max)
            c, s = math.cos(yaw), math.sin(yaw)
            fx, fy = vff[0] + self.tau * aff[0], vff[1] + self.tau * aff[1]   # model feedforward, world frame
            if self.drift_ff and self.drift is not None and now - self.drift[0] < 0.3:
                fx, fy = fx - self.drift[1], fy - self.drift[2]   # cancel the drift the EKF learnt
            if self.K_body:  # per body axis gain (model.py K_X, K_Y): the hunt flies sideways as well
                bf, bl = (c * fx + s * fy) / self.K_body[0], (-s * fx + c * fy) / self.K_body[1]
                fx, fy = c * bf - s * bl, s * bf + c * bl
            else:
                fx, fy = fx / self.K, fy / self.K
            ux = fx + self.kp * ex + self.integ[0]
            uy = fy + self.kp * ey + self.integ[1]
            if self.kd and self.vel is not None and now - self.vel[0] < 0.3:   # braking: damp the velocity error
                ux += self.kd * (vd[0] - self.vel[1])
                uy += self.kd * (vd[1] - self.vel[2])
            n = math.hypot(ux, uy)
            if n > 1.3 * self.v_max:
                ux, uy = ux * 1.3 * self.v_max / n, uy * 1.3 * self.v_max / n
            if v_cap is not None and self.vel is not None and now - self.vel[0] < 0.3:
                sp = math.hypot(self.vel[1], self.vel[2])
                if sp > v_cap:
                    dx, dy = self.vel[1] / sp, self.vel[2] / sp
                    k = min(self.K_body) if self.K_body else self.K
                    ua, lim = ux * dx + uy * dy, max(0.0, 2.0 * v_cap - sp) / k
                    if ua > lim:   # only the part along the motion: the sideways correction stays
                        ux, uy = ux - (ua - lim) * dx, uy - (ua - lim) * dy
            if climb or self.vz_inverse:
                # SIMPLE (Dec 7 15:58: the inverted-model law with braking on the measured climb rate oscillated
                # +-12 cm every 1.6 s at the hold, commands +-0.8): feedforward of the planned vertical speed through
                # the measured model (dead zone uz_dead, gain vz_gain) + a plain P on the height error. The
                # feedforward is open loop (it only depends on the reference), so it cannot oscillate; the P alone
                # leaves up to ~uz_dead / kpz of error at rest (~10 cm), which the balloon contact tolerates.
                # Dec 7 19:14: the inversion applied to the planned speed ALONE pushed down by >= uz_dead for any
                # planned descent (3 cm/s -> -0.18) and cancelled the P on a drone 26 cm too low (+0.31): it sent
                # +0.05..+0.14, inside the dead zone, and the drone sank 30 cm under the balloon. Now the WHOLE
                # desired vertical speed (planned + kvz * error) goes through the inverted model; below vz_db the
                # command is 0 (the Tello holds its height itself: no dead-zone kick at rest).
                v_cmd = vff[2] + self.kvz * ez
                uz = 0.0 if abs(v_cmd) < self.vz_db else math.copysign(self.uz_dead + abs(v_cmd) / self.vz_gain, v_cmd)
                uz = max(-self.uz_climb, min(self.uz_climb, uz))
            else:
                uz = max(-self.uz_max, min(self.uz_max, vff[2] + self.kp_z * ez))
            wz = max(-0.8, min(0.8, self.kp_yaw * wrap(yaw_t - yaw)))
            self.send(c * ux + s * uy, -s * ux + c * uy, uz, wz)
            e = math.hypot(ex, ey)
            errs.append(e)
            self.log.writerow([f"{time.time():.3f}", phase, *(f"{v:.3f}" for v in pd), f"{x:.3f}", f"{y:.3f}", f"{z:.3f}",
                               f"{vd[0]:.3f}", f"{vd[1]:.3f}", f"{now:.3f}"])
            # ztol: also wait for the height
            z_ok = ztol is None or abs(ez) < ztol
            if t > traj.T and ((e < tol and z_ok) or t > traj.T + settle):
                state["done"] = True
                return False
            return None
        self.run(traj.T + settle + 20.0, step, search_on_loss=False)
        if not errs:
            return None
        return {"T": traj.T, "rms": float(np.sqrt(np.mean(np.square(errs)))), "max": float(np.max(errs)),
                "dist": traj.d, "elapsed": time.monotonic() - t0, "frozen": frozen, "delay": gdelay}

    def lost_step(self):
        """One command while the markers are lost inside track(): hover. The hunt overrides it (search, then fly
        back above the pad; it then sets self.abandon so that the trajectory is dropped once they are found)."""
        self.send()

    def turn_to(self, yaw_t, timeout=6.0):
        def step():
            if self.pose_age() > 0.6:
                yaw = self.yaw_estimate()
                if yaw is None:
                    self.send()
                    return None
            else:
                yaw = self.pose[4]
            e = wrap(yaw_t - yaw)
            if abs(e) < math.radians(6):
                self.send()
                return False
            self.send(cw=max(-0.9, min(0.9, 1.2 * e)), blind=True)
            return None
        self.run(timeout, step, search_on_loss=False)

    def extra_check(self, traj):
        """A mission's own test of a trajectory (the hunt: the tetherball string); None = fine."""
        return None

    def qkw(self):
        return {"u_max": self.u_max, "tau": self.tau, "K": self.K}

    def here(self):
        """Current position, height brought back inside the limits (a small overshoot above 2.1 m must not make
        every next trajectory 'unsafe')."""
        _, x, y, z, _ = self.pose
        return np.array([x, y, min(max(z, self.z_lim[0]), self.z_lim[1])])

    def roomy(self, x, y, extra):
        return not self.zone or "grid" not in self.zone or clearance(self.zone, x, y)[0] >= self.zone["margin"] + extra

    # ---------------------------------------------------------------- missions
    def patrol(self):
        f = self.zone
        yc = (f["y_min"] + f["y_max"]) / 2
        z = min(max(self.z_fly, self.z_lim[0]), self.z_lim[1])
        # leg ends with room around them (margin + 35 cm): at 0.8 m/s the driver's guard, which looks ~1 s ahead,
        # would otherwise brake before the end of every leg (seen in the simulation)
        xc = (f["x_min"] + f["x_max"]) / 2
        xa = next((x for x in np.arange(xc, f["x_min"] - 0.5, -0.05) if not self.roomy(x, yc, 0.35)), f["x_min"]) + 0.05
        xb = next((x for x in np.arange(xc, f["x_max"] + 0.5, 0.05) if not self.roomy(x, yc, 0.35)), f["x_max"]) - 0.05
        a = np.array([xa, yc, z])
        b = np.array([xb, yc, z])
        yaw = self.p0[3]
        self.say(f"Patrol: {self.legs} legs between x {a[0]:+.2f} and {b[0]:+.2f} m (y {yc:+.2f}), "
                 f"v_max {self.v_max} m/s, a_max {self.a_max} m/s2")
        self.track(Quintic(self.here(), a, 0.4, 0.5, **self.qkw()), yaw, "patrol-start")
        for k in range(self.legs):
            src, dst = (a, b) if k % 2 == 0 else (b, a)
            r = self.track(Quintic(self.here(), dst, self.v_max, self.a_max, **self.qkw()), yaw, f"patrol-{k + 1}")
            if r:
                self.results.append(("patrol", k + 1, r))
                self.say(f"  leg {k + 1}: {r['dist']:.2f} m in {r['T']:.1f} s planned ({r['elapsed']:.1f} s real), "
                         f"tracking error rms {r['rms'] * 100:.0f} cm, max {r['max'] * 100:.0f} cm")

    def point_in_front(self, m, d):
        n = m.R[:, 2].copy()
        n[2] = 0.0
        n /= np.linalg.norm(n)
        z = min(max(m.t[2], self.z_lim[0]), self.z_lim[1])
        for k in range(40):
            q = np.array([m.t[0] + (d + 0.05 * k) * n[0], m.t[1] + (d + 0.05 * k) * n[1], z])
            if self.roomy(q[0], q[1], 0.15):
                return q, n
        return None, n

    def strike(self):
        home = self.here()
        for mid in self.targets:
            m = self.markers.get(mid)
            if m is None:
                self.say(f"marker {mid} not in the map, skipped")
                continue
            hit, n = self.point_in_front(m, self.strike_d)
            back, _ = self.point_in_front(m, self.retreat_d)
            if hit is None or back is None:
                self.say(f"marker {mid}: no safe strike point, skipped")
                continue
            yaw = math.atan2(-n[1], -n[0])
            self.say(f"Strike marker {mid}: get ready at {self.retreat_d:.1f} m, dash to "
                     f"{np.linalg.norm(hit[:2] - m.t[:2]):.2f} m, retreat")
            self.track(Quintic(self.here(), back, 0.5, 0.6, **self.qkw()), yaw, f"ready-{mid}")
            self.turn_to(yaw)
            t_dash = time.monotonic()
            r = self.track(Quintic(self.here(), hit, self.v_max, self.a_max, **self.qkw()), yaw, f"dash-{mid}", settle=1.0, tol=0.10)
            closest = self.closest_since(t_dash, m, n)
            self.run(0.3, lambda: self.send())
            r2 = self.track(Quintic(self.here(), back, self.v_max, self.a_max, **self.qkw()), yaw, f"retreat-{mid}")
            if r:
                r["closest"] = closest
                r["overshoot"] = max(0.0, (np.linalg.norm(hit[:2] - m.t[:2])) - closest)
                self.results.append(("strike", mid, r))
                self.say(f"  dash {r['dist']:.2f} m in {r['elapsed']:.1f} s, closest approach {closest:.2f} m "
                         f"(target {np.linalg.norm(hit[:2] - m.t[:2]):.2f}, overshoot {r['overshoot'] * 100:.0f} cm), "
                         f"tracking rms {r['rms'] * 100:.0f} cm")
            if r2 is None:
                break
        self.track(Quintic(self.here(), home, 0.5, 0.6, **self.qkw()), self.p0[3], "home")

    def closest_since(self, t0, m, n):
        """Closest horizontal distance to the marker plane since t0 (from the tracking log of this flight)."""
        self.log_f.flush()
        best = 9.0
        with open(self.out / "tracking.csv") as f:
            for r in csv.DictReader(f):
                if float(r["t_steady"]) >= t0:
                    d = (float(r["x"]) - m.t[0]) * n[0] + (float(r["y"]) - m.t[1]) * n[1]
                    best = min(best, d)
        return best

    def main(self):
        self.prepare()
        if not self.zone:
            raise Abort("no flight zone (config/flight_zone.yaml): strike missions need the free space")
        if "patrol" in self.mode:
            self.patrol()
        if "strike" in self.mode:
            self.strike()
        self.summary()
        self.return_home()
        self.say("Done: landing.")

    def summary(self):
        if not self.results:
            return
        lines = ["kind,id,distance_m,planned_s,real_s,rms_cm,max_cm,closest_m,overshoot_cm"]
        for kind, k, r in self.results:
            lines.append(f"{kind},{k},{r['dist']:.2f},{r['T']:.2f},{r['elapsed']:.2f},{r['rms'] * 100:.1f},"
                         f"{r['max'] * 100:.1f},{r.get('closest', float('nan')):.2f},{r.get('overshoot', float('nan')) * 100:.1f}")
        (self.out / "results.csv").write_text("\n".join(lines) + "\n")
        self.say("Results:\n  " + "\n  ".join(lines))

    def close(self):
        super().close()
        self.log_f.close()


def main():
    run(Strike)


if __name__ == "__main__":
    main()
