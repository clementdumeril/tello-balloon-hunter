"""Controller simulations from the project's own code, on a simulated clock.

    python sim_controller.py hold   # position hold + safety chain   -> media/fig_sim_hold.png
    python sim_controller.py dash   # the hunt's dashes, sim vs real -> media/sim_dashes.mp4 (+ .png poster)

What runs is the flight code itself:
  - drone:       sim/fake_world.py FakeWorld.step (identified model: delay L_u, first order tau, gains K_x, K_y)
  - estimator:   core/ekf_core.py DroneEKF, fed with delayed noisy marker poses (L_v) and the commands really sent
  - driver:      core/safety.py CommandFilter.filter at 20 Hz (position hold, ceiling, band, zone, wall guards)
  - mission:     missions/hunt.py Hunt.plan_dash + missions/strike.py Strike.track (feedforward + PI on the EKF)
Only the ROS plumbing is replaced: messages become function calls, time.monotonic() becomes the sim clock.
"""
import csv
import io
import math
import os
import sys
import types
from collections import deque

import numpy as np

from tbh_style import C, DATA, MEDIA, REPO, plt, save

# ---------------------------------------------------------------- sim clock + ROS stand-ins
NOW = [1000.0]


def clock():
    return NOW[0]


SIMTIME = types.SimpleNamespace(monotonic=clock, time=clock, sleep=lambda s: None)


def stub_ros():
    """missions/base.py imports rclpy, ROS messages and termios (Linux): empty stand-ins, nothing of them is used."""
    class _Any:
        def __init__(self, *a, **k):
            pass

    mods = {
        "rclpy": {"spin_once": None, "init": None, "shutdown": None, "ok": None},
        "rclpy.node": {"Node": _Any},
        "rclpy.signals": {"SignalHandlerOptions": _Any},
        "rclpy.time": {}, "rclpy.duration": {}, "rclpy.qos": {},
        "geometry_msgs": {}, "geometry_msgs.msg": {"PoseWithCovarianceStamped": _Any, "Twist": _Any,
                                                  "PoseStamped": _Any, "Vector3Stamped": _Any, "TwistStamped": _Any},
        "sensor_msgs": {}, "sensor_msgs.msg": {"CameraInfo": _Any, "Image": _Any},
        "std_msgs": {}, "std_msgs.msg": {"String": _Any, "Float32": _Any},
        "std_srvs": {}, "std_srvs.srv": {"Trigger": _Any},
        "visualization_msgs": {}, "visualization_msgs.msg": {"Marker": _Any, "MarkerArray": _Any},
        "termios": {}, "tty": {},
    }
    for name, attrs in mods.items():
        if name not in sys.modules:
            m = types.ModuleType(name)
            m.__dict__.update(attrs)
            m.__getattr__ = lambda n, _A=_Any: _A   # any other name: a stand-in class
            sys.modules[name] = m


stub_ros()
from tello_driver.core import model as M  # noqa: E402
from tello_driver.core.ekf_core import IDX, IDY, IVX, IVY, IVZ, IX, IY, IYAW, IZ, DroneEKF  # noqa: E402
from tello_driver.core.safety import CommandFilter  # noqa: E402
from tello_driver.core.zone import load_zone  # noqa: E402
from tello_driver.missions import base, hunt, strike  # noqa: E402
from tello_driver.sim import fake_world as FW  # noqa: E402

for mod in (FW, base, strike, hunt):
    mod.time = SIMTIME

LG, YG = FW.LIN_GAIN, FW.YAW_GAIN
DT = 0.01


class Sim:
    """FakeWorld + delayed noisy marker poses + DroneEKF + CommandFilter, as wired by the ROS nodes."""

    def __init__(self, p0, yaw0, drift=(0.0, 0.0), pose_noise=0.012, seed=1, zone=None):
        os.environ["FAKE_DRIFT"] = f"{drift[0]},{drift[1]}"
        self.rng = np.random.default_rng(seed)
        w = object.__new__(FW.FakeWorld)          # the dynamics only (no marker rendering)
        w.p, w.v, w.yaw, w.yaw_rate = np.array(p0, float), np.zeros(3), float(yaw0), 0.0
        w.rc, w.rc_queue, w.flying, w.z_target, w.t = (0, 0, 0, 0), [], True, None, clock()
        self.w = w
        self.ekf = DroneEKF(K_xy=M.K_MEAN, K_x=M.K_X, K_y=M.K_Y, tau_xy=M.TAU_XY, K_z=M.K_Z, tau_z=M.TAU_Z,
                            K_w=M.K_W, L_u=M.L_U, L_v=M.L_V)
        self.ekf.init_at(clock(), *p0, yaw0, sigma_p=0.02)
        self.warnings = []
        self.safety = CommandFilter(zone=zone, clock=clock, warn=lambda msg: self.warnings.append((clock(), msg)))
        self.truth = deque()                      # (t, x, y, z, yaw) for the delayed poses
        self.noise = pose_noise
        self.markers = True
        self.request = (0, 0, 0, 0)
        self.sent = (0, 0, 0, 0)
        self.k = 0
        self.log = []

    def tick(self):
        """10 ms: the drone moves; poses at 25 Hz (L_v late), telemetry at 10 Hz, driver at 20 Hz."""
        NOW[0] = round(NOW[0] + DT, 6)
        self.k += 1
        w, e, t = self.w, self.ekf, clock()
        w.step()
        self.truth.append((t, *w.p, w.yaw))
        while self.truth[0][0] < t - 1.0:
            self.truth.popleft()
        if self.k % 4 == 0 and self.markers:      # a marker pose of the image taken L_v ago
            old = next(s for s in self.truth if s[0] >= t - M.L_V - 1e-9)
            z = np.array(old[1:]) + np.r_[self.rng.normal(0, self.noise, 3), self.rng.normal(0, 0.01)]
            e.predict(t)
            e.update_pose(t, z, 0.02, math.radians(1.5))
        if self.k % 10 == 0:
            e.predict(t)
            e.update_height(w.p[2] + self.rng.normal(0, 0.01))
            e.update_imu_yaw(w.yaw)
        if self.k % 5 == 0:
            self.driver()

    def driver(self):
        """core/driver.py on_timer: EKF outputs to the safety layer, filter, send, publish rc_sent to the EKF."""
        e, t, w = self.ekf, clock(), self.w
        e.predict(t)
        s = e.s
        self.safety.on_pose(s[IX], s[IY], s[IZ], s[IYAW], e.sigma_xy(), math.sqrt(e.P[IZ, IZ]))
        self.safety.on_ekf_velocity(s[IVX], s[IVY], s[IVZ])
        self.safety.on_ekf_drift(s[IDX], s[IDY])
        self.sent = self.safety.filter(self.request, w.p[2], w.v[2], True)
        w.rc = self.sent
        e.add_command(t, [self.sent[1] * LG, -self.sent[0] * LG, self.sent[2] * LG, -self.sent[3] * YG])
        ht = self.safety.hold_target
        self.log.append((t, *w.p, w.yaw, s[IX], s[IY], s[IZ], e.sigma_xy(), *self.request, *self.sent,
                         *(ht[:2] if ht else (np.nan, np.nan)), self.markers))

    def pose(self):
        """What a mission receives on /ekf/pose (base.on_pose): None when too uncertain."""
        e = self.ekf
        return None if e.sigma_xy() > 0.25 else (clock(), e.s[IX], e.s[IY], e.s[IZ], e.s[IYAW])


# ---------------------------------------------------------------- (b) position hold + safety chain
def run_hold():
    NOW[0] = 1000.0
    sim = Sim(p0=(0.0, 1.70, 1.80), yaw0=math.radians(-120), drift=(0.05, -0.04))
    t0 = clock()
    # (start, end, rc request (lr, fb, ud, yaw), markers in view)
    plan = [(0, 3, (0, 0, 0, 0), True), (3, 4.5, (0, 50, 0, 0), True), (4.5, 9, (0, 0, 0, 0), True),
            (9, 11.5, (0, 0, 60, 0), True), (11.5, 15, (0, 0, 0, 0), True), (15, 19, (0, 0, 0, 0), False),
            (19, 24, (0, 0, 0, 0), True)]
    for a, b, rc, mk in plan:
        sim.request, sim.markers = rc, mk
        while clock() - t0 < b - 1e-9:
            sim.tick()
    L = np.array(sim.log, float)
    t = L[:, 0] - t0
    keys = sorted({m.split(":")[0][:40] for _, m in sim.warnings})
    print("guards that acted:", keys)

    fig, axs = plt.subplots(4, 1, figsize=(7.3, 5.6), sharex=True,
                            gridspec_kw={"height_ratios": [1.25, 1, 0.9, 0.9]})
    shade = [(3, 4.5, "forward"), (9, 11.5, "up"), (15, 19, "markers hidden")]
    for a in axs:
        for lo, hi, _ in shade:
            a.axvspan(lo, hi, color=C["grey"], alpha=0.13, lw=0)
    for lo, hi, txt in shade:
        axs[0].text((lo + hi) / 2, 1.04, txt, transform=axs[0].get_xaxis_transform(), ha="center", fontsize=7.5,
                    color=C["mute"])
    a = axs[0]
    for col, lab, cl in ((1, "$x$", C["tello"]), (2, "$y$", C["cam"])):
        a.plot(t, L[:, col], color=cl, lw=1.4, label=f"{lab} true")
        a.plot(t, L[:, col + 4], color=cl, lw=0.9, ls=(0, (3, 1.5)), label=f"{lab} EKF")
    a.plot(t, L[:, 17], color=C["ink"], lw=0.8, ls=":", label="hold target")
    a.plot(t, L[:, 18], color=C["ink"], lw=0.8, ls=":")
    a.set_ylabel("position [m]")
    a.legend(loc="center left", bbox_to_anchor=(1.0, 0.5), fontsize=7)
    a = axs[1]
    a.plot(t, L[:, 3], color=C["tello"], lw=1.4, label="height")
    a.axhline(2.6, color=C["red"], lw=0.8, ls="--")
    a.text(0.3, 2.62, "ceiling 2.6 m", fontsize=7, color=C["red"], va="bottom")
    a.set_ylim(1.6, 2.85)
    a.set_ylabel("$z$ [m]")
    a = axs[2]
    a.plot(t, L[:, 10], color=C["grey"], lw=1.6, label="fb requested")
    a.plot(t, L[:, 14], color=C["tello"], lw=1.0, label="fb sent")
    a.plot(t, L[:, 11], color="#c9b8e8", lw=1.6, label="ud requested")
    a.plot(t, L[:, 15], color="#6b4fa8", lw=1.0, label="ud sent")
    a.set_ylabel("rc command")
    a.legend(loc="center left", bbox_to_anchor=(1.0, 0.5), fontsize=7)
    a = axs[3]
    a.plot(t, L[:, 8] * 100, color=C["ekf"], lw=1.3)
    a.axhline(12, color=C["mute"], lw=0.7, ls="--")
    a.text(0.3, 13, "hold needs $\\sigma_{xy}<12$ cm", fontsize=7, color=C["mute"])
    a.set_ylabel(r"$\sigma_{xy}$ [cm]")
    a.set_xlabel("simulated time [s]")
    a.set_xlim(0, t[-1])
    fig.align_ylabels(axs)
    fig.tight_layout(h_pad=0.4)
    save(fig, "fig_sim_hold.png")
    # numbers for the caption
    m = (t > 6) & (t < 9)
    d = np.hypot(L[m, 1] - L[m, 17], L[m, 2] - L[m, 18])
    print(f"hold after release: true distance to target, max {d.max() * 100:.1f} cm, mean {d.mean() * 100:.1f} cm")
    print(f"max height {L[:, 3].max():.2f} m")
    m = (t > 15) & (t < 19)
    print(f"markers hidden: drift of the true position {np.hypot(*(L[m][-1, 1:3] - L[m][0, 1:3])) * 100:.0f} cm,"
          f" sigma at the end {L[m][-1, 8] * 100:.0f} cm")


# ---------------------------------------------------------------- (c) the hunt's dashes
class SimHunt(hunt.Hunt):
    """The real Hunt.plan_dash and Strike.track, with send/run/pose wired to the simulation."""

    def __init__(self, sim, zone):
        self.sim = sim
        self.zone, self.z_lim, self.z_reach_p = zone, (1.70, 2.15), -1.0
        self.balloon_r, self.face, self.blue, self.blue_clear = 0.15, math.radians(-120), None, 0.5
        self.v_max, self.a_max, self.u_max = 0.8, 1.0, 0.9
        self.kp, self.kp_z, self.kp_yaw, self.ki = 0.8, 0.8, 1.0, 0.3
        self.K, self.tau, self.L_u = M.K_MEAN, M.TAU_XY, M.L_U
        self.K_body, self.through = (M.K_X, M.K_Y), 0.25
        self.integ = np.zeros(2)
        self.abandon = False
        self.max_rc = 80
        self.log = csv.writer(io.StringIO())
        self.pose = sim.pose()

    def say(self, text):
        print(text)

    def send(self, cx=0.0, cy=0.0, cz=0.0, cw=0.0, **kw):
        """base.Mission.send -> /tello/cmd_vel_safe -> driver.on_cmd (m/s, rad/s -> rc points)."""
        if self.pose_age() > 0.7 and not kw.get("blind"):
            cx = cy = cz = cw = 0.0
        c = self.sim.safety.clip
        self.sim.request = (c(-cy / LG), c(cx / LG), c(cz / LG), c(-cw / YG))

    def run(self, duration, step, search_on_loss=True):
        """base.Mission.run at RATE Hz, the simulation advancing in between."""
        end = clock() + duration
        while clock() < end:
            p = self.sim.pose()
            if p is not None:
                self.pose = p
            if step() is False:
                break
            for _ in range(int(round(1.0 / (base.RATE * DT)))):
                self.sim.tick()


def real_dashes():
    import pandas as pd
    tr = pd.read_csv(DATA / "hunt_20261204_204154" / "tracking.csv")
    run = (tr.phase != tr.phase.shift()).cumsum()
    out = []
    groups = [g for _, g in tr.groupby(run)]
    for i, g in enumerate(groups):
        if g.phase.iloc[0] == "dash":
            nxt = groups[i + 1] if i + 1 < len(groups) else g.iloc[:0]
            full = pd.concat([g, nxt])
            out.append(full.assign(ts=full.t - g.t.iloc[0]))
    return out


def run_dashes():
    from matplotlib.animation import FFMpegWriter
    from matplotlib.patches import Circle
    import imageio_ffmpeg
    plt.rcParams["animation.ffmpeg_path"] = imageio_ffmpeg.get_ffmpeg_exe()

    from make_figures import hunt_events
    zone = load_zone(REPO / "config" / "flight_zone_band.yaml")
    balloons = [b["p"] for b in hunt_events()]
    reals = real_dashes()
    sims = []
    for k, (B, real) in enumerate(zip(balloons, reals)):
        NOW[0] = 1000.0
        start = np.array([real.x.iloc[0], real.y.iloc[0], real.z.iloc[0]])
        sim = Sim(p0=start, yaw0=math.radians(-120), seed=10 + k, zone=None)
        for _ in range(100):                       # 1 s of hold before the balloon is seen
            sim.tick()
        h = SimHunt(sim, zone)
        traj, end, u = h.plan_dash(np.array(h.pose[1:4]), B)
        if traj is None:
            print(f"dash {k + 1}: refused by plan_dash ({end})")
            sims.append(None)
            continue
        t0, n0 = clock(), len(sim.log)
        res = h.track(traj, h.face, "dash", settle=1.0)
        L = np.array(sim.log[n0:], float)
        Ts = L[:, 0] - t0
        plan = np.array([traj.at(min(tt, traj.T))[0] for tt in Ts])
        dmin = np.min(np.linalg.norm(L[:, 1:4] - B, axis=1))
        print(f"dash {k + 1}: {traj.d:.2f} m in {traj.T:.1f} s planned, rms tracking {res['rms'] * 100:.0f} cm,"
              f" closest approach (true) {dmin * 100:.0f} cm")
        sims.append({"t": Ts, "p": L[:, 1:4], "ekf": L[:, 5:8], "plan": plan, "B": B, "T": traj.T, "dmin": dmin})

    # ---- animation: the four dashes side by side, simulated vs flown
    fps, dur = 25, max(s["t"][-1] for s in sims if s) + 0.5
    fig, axs = plt.subplots(1, 4, figsize=(8.0, 2.75))
    arts = []
    for k, (a, s, real) in enumerate(zip(axs, sims, reals)):
        if s is None:
            a.set_axis_off()
            arts.append(None)
            continue
        a.add_patch(Circle(s["B"][:2], 0.15, fc=C["red"], ec="none", alpha=0.25))
        a.add_patch(Circle(s["B"][:2], 0.25, fill=False, ec=C["red"], ls=":", lw=0.8))
        a.plot(s["plan"][:, 0], s["plan"][:, 1], color=C["ink"], lw=0.8, ls=(0, (2, 1.5)))
        r_line, = a.plot([], [], color=C["ekf"], lw=1.2, alpha=0.75)
        s_line, = a.plot([], [], color=C["tello"], lw=1.5)
        s_dot, = a.plot([], [], "o", color=C["tello"], ms=4.5)
        r_dot, = a.plot([], [], "o", color=C["ekf"], ms=3.5, alpha=0.75)
        c = (s["plan"].min(axis=0)[:2] + s["plan"].max(axis=0)[:2]) / 2
        a.set_xlim(c[0] - 0.75, c[0] + 0.75)
        a.set_ylim(c[1] - 0.75, c[1] + 0.75)
        a.set_aspect("equal")
        a.tick_params(labelsize=7)
        a.set_xlabel("$x$ [m]")
        a.set_title(f"dash {k + 1}", loc="left", fontsize=8.5)
        txt = a.text(0.03, 0.04, "", transform=a.transAxes, fontsize=7, color=C["ink"])
        arts.append((s_line, s_dot, r_line, r_dot, txt))
    axs[0].set_ylabel("$y$ [m]")
    clock_txt = fig.text(0.995, 0.97, "", ha="right", va="top", fontsize=8, color=C["mute"])
    from matplotlib.lines import Line2D
    fig.legend([Line2D([], [], color=C["ink"], lw=0.8, ls=(0, (2, 1.5))), Line2D([], [], color=C["tello"], lw=1.5),
                Line2D([], [], color=C["ekf"], lw=1.2)],
               ["planned (hunt planner)", "simulated (tracking law + identified model)", "flown on Dec 4 (EKF estimate)"],
               loc="lower center", ncol=3, bbox_to_anchor=(0.5, -0.01), fontsize=7.5)
    fig.tight_layout(rect=(0, 0.07, 1, 0.95), w_pad=0.5)

    def draw(tf):
        for s, real, art in zip(sims, reals, arts):
            if art is None:
                continue
            s_line, s_dot, r_line, r_dot, txt = art
            m = s["t"] <= tf
            s_line.set_data(s["p"][m, 0], s["p"][m, 1])
            if m.any():
                s_dot.set_data([s["p"][m][-1, 0]], [s["p"][m][-1, 1]])
            mr = (real.ts <= min(tf, s["t"][-1])).values
            r_line.set_data(real.x[mr], real.y[mr])
            if mr.any():
                r_dot.set_data([real.x[mr].iloc[-1]], [real.y[mr].iloc[-1]])
            d = np.linalg.norm(s["p"][m] - s["B"], axis=1).min() if m.any() else np.nan
            txt.set_text(f"sim closest {d * 100:.0f} cm" if m.any() else "")
        clock_txt.set_text(f"t = {tf:4.1f} s after the balloon is seen")

    MEDIA.mkdir(exist_ok=True)
    w = FFMpegWriter(fps=fps, codec="libx264", extra_args=["-pix_fmt", "yuv420p", "-crf", "23", "-movflags", "+faststart"])
    with w.saving(fig, str(MEDIA / "sim_dashes.mp4"), dpi=160):
        for tf in np.arange(0, dur, 1.0 / fps):
            draw(tf)
            w.grab_frame()
    draw(dur)
    fig.savefig(MEDIA / "sim_dashes.png", dpi=200)
    plt.close(fig)
    print("wrote", MEDIA / "sim_dashes.mp4")


if __name__ == "__main__":
    what = sys.argv[1:] or ["hold", "dash"]
    if "hold" in what:
        run_hold()
    if "dash" in what:
        run_dashes()
