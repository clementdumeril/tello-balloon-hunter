"""Figures of the project page, from the flight logs and the project's own code (nothing drawn by hand).

    python make_figures.py            # all
    python make_figures.py ident map  # some

Data: the session folders of ~/tello_ws/sessions (or TBH_DATA=<copy>).
"""
import math
import pickle
import re
import sys

import numpy as np
import pandas as pd
import yaml
from matplotlib.patches import Circle, Rectangle

from tbh_style import C, DATA, HERE, REPO, plt, save

from tello_driver.core import model as M  # noqa: E402
from tello_driver.identification import step_fit as SF  # noqa: E402

IDENT, VALID = DATA / "step_20261113_180041", DATA / "stepval_20261113_181035"
HUNT4, ROS4 = DATA / "hunt_20261204_204154", DATA / "20261204_204154"
HUNT3 = DATA / "hunt_20261203_113011"
HUNT7, ROS7 = DATA / "hunt_20261207_161826", DATA / "20261207_161824"
CACHE = HERE / ".cache"
AX_NAME = {"x": "forward $x$", "y": "left $y$", "yaw": r"yaw $\psi$"}


# ------------------------------------------------------------------ identification
def ident_results():
    """step_fit.fit_axis on the identification flight (the grid search takes a minute: cached)."""
    CACHE.mkdir(exist_ok=True)
    f = CACHE / "ident.pkl"
    if f.exists():
        return pickle.load(open(f, "rb"))
    segs, poses, _ = SF.load(IDENT)
    res = {}
    for ax in ("x", "y"):
        r = SF.fit_axis([s for s in segs.values() if s["axis"] == ax], poses)
        res[ax] = r
    pickle.dump(res, open(f, "wb"))
    return res


def fig_ident():
    res = ident_results()
    fig, axs = plt.subplots(2, 1, figsize=(7.2, 3.6), sharex=False)
    for a, (ax, r) in zip(axs, res.items()):
        model, meas, data = r["_fit"]
        k, t0 = 0, data[0][1][0]
        for j, (s, t, _y) in enumerate(data):
            n = len(t)
            first = j == 0
            a.step(s["t"] - t0, meas[k] + s["u"] * 0.5, where="post", color=C["grey"], lw=0.8,
                   label=r"command $u$ (scaled)" if first else None)
            a.plot(t - t0, meas[k:k + n], ".", ms=1.6, color=C["tello"], label="ArUco pose" if first else None)
            a.plot(t - t0, model[k:k + n], "-", color=C["ekf"], lw=1.1, label="model" if first else None)
            k += n
        a.set_title(f"{AX_NAME[ax]}:  $K={r['K']:.2f}$,  $L+\\tau={r['L'] + r['tau']:.2f}$ s,  fit {r['fit']:.0f} %",
                    loc="left")
        a.set_ylabel("position [m]")
    axs[0].legend(loc="lower right", bbox_to_anchor=(1.0, 0.98), ncol=3, fontsize=7.5, markerscale=3)
    axs[-1].set_xlabel("time in the identification flight [s]")
    fig.tight_layout(h_pad=0.6)
    save(fig, "fig_ident_fit.png")

    fig, axs = plt.subplots(1, 2, figsize=(6.4, 2.7), sharey=True)
    for a, (ax, r) in zip(axs, res.items()):
        rel = np.log10(r["J"] / np.nanmin(r["J"]))
        cs = a.contourf(SF.LS_FINE, SF.TAUS_FINE, np.minimum(rel, 1.0), levels=20, cmap="Greys")
        a.contour(SF.LS_FINE, SF.TAUS_FINE, rel, levels=[np.log10(1.1)], colors=[C["ekf"]], linewidths=1.1)
        a.plot(r["loo"][:, 2], r["loo"][:, 1], ".", color=C["tello"], ms=5, label="leave one doublet out")
        a.plot(r["L"], r["tau"], "*", color=C["red"], ms=10, label="best fit")
        a.set_xlabel("delay $L$ [s]")
        a.set_title(AX_NAME[ax], loc="left")
        a.grid(False)
    axs[0].set_ylabel(r"time constant $\tau$ [s]")
    axs[0].legend(loc="upper right", fontsize=7, frameon=True, facecolor="white", edgecolor="none", framealpha=0.9)
    cb = fig.colorbar(cs, ax=axs.tolist(), shrink=0.9, pad=0.02)
    cb.set_label(r"$\log_{10} J/J_{\min}$")
    save(fig, "fig_ident_costmap.png")


def fig_validation():
    new = SF.read_model(IDENT)
    segs, poses, _ = SF.load(VALID)
    axes = [ax for ax in ("x", "y", "yaw") if ax in new]
    fig, axs = plt.subplots(len(axes), 1, figsize=(7.2, 1.55 * len(axes) + 0.5))
    for a, ax in zip(axs, axes):
        data = [(s, *SF.measured(s, poses)) for s in segs.values() if s["axis"] == ax]
        data = [d for d in data if d[1] is not None]
        t = np.concatenate([d[1] for d in data]) - data[0][1][0]
        fits = {}
        for name, (K, tau, L) in (("previous", SF.MODEL_IN_USE[ax]), ("identified", new[ax])):
            g = [SF.response(s["t"], s["u"], tt, tau, L) for s, tt, _ in data]
            _, sse, model, meas = SF.solve(data, g, K=K)
            fits[name] = (model, meas, SF.fit_percent(data, model, meas))
        meas = fits["identified"][1]
        a.plot(t, meas, ".", ms=1.6, color=C["tello"], label="ArUco pose")
        a.plot(t, fits["previous"][0], ".", ms=1.0, color=C["grey"],
               label=f"previous model  ({fits['previous'][2]:.0f} %)")
        a.plot(t, fits["identified"][0], ".", ms=1.0, color=C["ekf"],
               label=f"identified model  ({fits['identified'][2]:.0f} %)")
        a.set_ylabel("[rad]" if ax == "yaw" else "[m]")
        a.set_title(AX_NAME[ax], loc="left")
        a.legend(loc="lower right", bbox_to_anchor=(1.0, 0.97), ncol=3, fontsize=7, markerscale=5)
    axs[-1].set_xlabel("time in the validation flight [s]  (doublets of each axis, end to end)")
    fig.tight_layout(h_pad=0.5)
    save(fig, "fig_ident_validation.png")


# ------------------------------------------------------------------ the Dec 4 hunt
def hunt_events(hunt=HUNT4):
    m = pd.read_csv(hunt / "mission.csv")
    balloons = []
    for t, txt in zip(m.t, m.text):
        g = re.search(r"RED BALLOON at \(([-+.\d]+), ([-+.\d]+), ([-+.\d]+)\)", txt)
        if g:
            balloons.append({"t": t, "p": np.array([float(v) for v in g.groups()])})
        g = re.search(r"closest approach (\d+) cm", txt)
        if g and balloons:
            balloons[-1]["closest"] = int(g.group(1))
            balloons[-1]["hit"] = "HIT" in txt
            r = re.search(r"([\d.]+) s from detection to dash", txt)
            balloons[-1]["react"] = float(r.group(1)) if r else math.nan
        if txt.startswith("STOP") and balloons and "closest" not in balloons[-1]:
            balloons[-1]["stop"] = txt
    return balloons


def session_start(folder):
    """The session folder is named after its local start time (Berkeley)."""
    from datetime import datetime
    from zoneinfo import ZoneInfo
    return datetime.strptime(folder.name[-15:], "%Y%m%d_%H%M%S").replace(
        tzinfo=ZoneInfo("America/Los_Angeles")).timestamp()


def phases(tr):
    """Contiguous runs of the same phase in tracking.csv: list of (phase, frame)."""
    run = (tr.phase != tr.phase.shift()).cumsum()
    return [(g.phase.iloc[0], g) for _, g in tr.groupby(run)]


def fig_map(hunt=HUNT4, ros=ROS4, hold=(0.0, 1.70), out="fig_hunt_map.png", landed="no hit (landed)"):
    tr = pd.read_csv(hunt / "tracking.csv")
    P = pd.read_csv(hunt / "poses.csv")
    mk = yaml.safe_load(open(ros / "markers.yaml"))["markers"]
    cam = yaml.safe_load(open(ros / "ext_camera.yaml"))
    zone = yaml.safe_load(open(REPO / "config" / "flight_zone_band.yaml"))
    balloons = hunt_events(hunt)
    many = len(balloons) > 6

    fig, a = plt.subplots(figsize=(4.6, 4.9))
    a.add_patch(Rectangle((zone["x_min"], zone["y_min"]), zone["x_max"] - zone["x_min"], zone["y_max"] - zone["y_min"],
                          fill=False, ls="--", lw=0.8, ec=C["mute"]))
    a.text(zone["x_max"] - 0.02, zone["y_min"] + 0.03, "flight zone", ha="right", va="bottom", fontsize=7, color=C["mute"])
    for m in mk:
        yaw = math.radians(m["yaw_deg"])
        dx, dy = -math.sin(yaw) * 0.09, math.cos(yaw) * 0.09   # the marker's extent along its wall
        a.plot([m["x"] - dx, m["x"] + dx], [m["y"] - dy, m["y"] + dy], color=C["ink"], lw=2.2, solid_capstyle="butt")
    a.plot([], [], color=C["ink"], lw=2.2, label=f"ArUco markers ({len(mk)})")
    a.plot(P.x, P.y, color=C["ekf"], lw=0.6 if many else 0.9, alpha=0.6 if many else 0.9,
           label="drone estimate (marker poses)")
    for ph, g in phases(tr):
        if ph == "dash":
            a.plot(g.xd, g.yd, color=C["ink"], lw=0.8, ls=(0, (2, 1.5)))
    a.plot([], [], color=C["ink"], lw=0.8, ls=(0, (2, 1.5)), label="planned dashes")
    for i, b in enumerate(balloons):
        hit = "closest" in b
        a.add_patch(Circle(b["p"][:2], 0.15, fc=C["red"], ec="none",
                           alpha=(0.35 if many else 0.85) if hit else 0.2))
        if many:   # many balloons: only the dash number, the distances are in the table
            a.text(b["p"][0], b["p"][1], str(i + 1), fontsize=6.5, va="center", ha="center", color="white",
                   fontweight="bold")
            continue
        lab = f"{i + 1}: {b['closest']} cm" if hit else f"{i + 1}: {landed}"
        dx, ha = (-0.18, "right") if i == 0 else (0.18, "left")
        a.text(b["p"][0] + dx, b["p"][1], lab, fontsize=7.5, va="center", ha=ha, color=C["ink"],
               bbox=dict(fc="white", ec="none", alpha=0.8, pad=0.6))
    a.plot([], [], "o", color=C["red"], ms=7, label="red balloons (dash number)" if many else
           "red balloons (closest approach)")
    a.plot(*hold, "+", color=C["ink"], ms=9, mew=1.4, label="hold point")
    cx, cy = cam["C_map"][0], cam["C_map"][1]
    ax_ = np.array(cam["R_cam_to_map"])[:, 2]
    a.plot(cx, cy, "^", color=C["cam"], ms=8, label="Logitech C922")
    a.annotate("", xy=(cx + 0.45 * ax_[0], cy + 0.45 * ax_[1]), xytext=(cx, cy),
               arrowprops=dict(arrowstyle="->", color=C["cam"], lw=1.1))
    a.set_aspect("equal")
    a.set_xlim(-1.45, 1.75)
    a.set_ylim(-0.2, 3.4)
    a.set_xlabel("$x$ [m]  (map frame)")
    a.set_ylabel("$y$ [m]")
    a.legend(loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=2, fontsize=7.2, handlelength=1.6)
    save(fig, out)


def fig_dashes(hunt=HUNT4, ros=ROS4, out="fig_hunt_dashes.png", rows=1, cols=4, landed="landed on the way back"):
    tr = pd.read_csv(hunt / "tracking.csv")
    bl = pd.read_csv(ros / "balloons.csv")
    bl["t"] += session_start(ros)   # the recorder logs the time since the session started
    balloons = hunt_events(hunt)
    runs = phases(tr)
    dashes = [(i, g) for i, (ph, g) in enumerate(runs) if ph == "dash"]
    fig, axs = plt.subplots(rows, cols, figsize=(7.4, 2.35 * rows if rows == 1 else 1.55 * rows + 0.5))
    axs = np.atleast_1d(axs).ravel()
    for a in axs[len(dashes):]:
        a.axis("off")
    for k, (a, (i, g)) in enumerate(zip(axs, dashes)):
        b = balloons[k]
        back = runs[i + 1][1] if i + 1 < len(runs) else None
        a.plot(g.xd, g.yd, color=C["ink"], lw=0.9, ls=(0, (2, 1.5)), label="planned")
        a.plot(g.x, g.y, color=C["ekf"], lw=1.3, label="estimated")
        if back is not None:
            a.plot(back.x, back.y, color=C["ekf"], lw=0.8, alpha=0.35, label="way back")
        w = bl[(bl.t >= g.t.iloc[0] - 1.0) & (bl.t <= g.t.iloc[-1] + 1.0) & (bl.red_stale == 0)]
        if len(w):
            a.plot(w.red_x, w.red_y, color=C["red"], lw=0.8, alpha=0.8, label="balloon (Logitech)")
        a.add_patch(Circle(b["p"][:2], 0.15, fc=C["red"], ec="none", alpha=0.25))
        a.add_patch(Circle(b["p"][:2], 0.25, fill=False, ec=C["red"], ls=":", lw=0.8))
        a.plot(g.x.iloc[0], g.y.iloc[0], "o", ms=3.5, color=C["ekf"])
        res = f"{b['closest']} cm" if "closest" in b else landed
        a.set_title(f"dash {k + 1}: {res}", loc="left", fontsize=8.5 if rows == 1 else 7)
        c = (np.array([g.xd.min(), g.yd.min()]) + np.array([g.xd.max(), g.yd.max()])) / 2
        a.set_xlim(c[0] - 0.75, c[0] + 0.75)
        a.set_ylim(c[1] - 0.75, c[1] + 0.75)
        a.set_aspect("equal")
        a.tick_params(labelsize=7 if rows == 1 else 5.5)
        if rows > 1:
            a.set_xticks([])
            a.set_yticks([])
    if rows == 1:
        axs[0].set_ylabel("$y$ [m]")
        for a in axs:
            a.set_xlabel("$x$ [m]")
    h, l = [], []
    for a in axs[:len(dashes)]:
        for x, y in zip(*a.get_legend_handles_labels()):
            if y not in l:
                h.append(x)
                l.append(y)
    fig.legend(h, l, loc="lower center", ncol=5, bbox_to_anchor=(0.5, -0.04 if rows == 1 else 0.0), fontsize=7.5)
    fig.tight_layout(rect=(0, 0.06 if rows == 1 else 0.05, 1, 1), w_pad=0.6)
    save(fig, out)


def fig_map7():
    fig_map(HUNT7, ROS7, hold=(0.0, 1.30), out="fig_hunt7_map.png")


def fig_dashes7():
    fig_dashes(HUNT7, ROS7, out="fig_hunt7_dashes.png", rows=2, cols=7, landed="zone guard, landed")


# ------------------------------------------------------------------ EKF without markers
def replay_events(flight, sent):
    """tools/ekf_replay.load (poses, telemetry) with the commands really sent (what the EKF node receives)."""
    import csv
    sys.path.insert(0, str(REPO / "tools"))
    import ekf_replay as R
    ev = [e for e in R.load(flight) if e[1] != "cmd"]
    t0, t1 = ev[0][0], ev[-1][0]
    cmd = [(float(r["t"]), "cmd", np.array([float(r[k]) for k in ("cx", "cy", "cz", "cw")]))
           for r in csv.DictReader(open(sent))]
    return R, sorted(ev + [c for c in cmd if t0 - 1 <= c[0] <= t1], key=lambda e: e[0])


def fig_ekf_blackout():
    """tools/ekf_replay.py on two real flights, model.py parameters: marker poses hidden 5 s every 12 s, the EKF
    estimate compared with the hidden poses, against the last known pose."""
    kw = dict(K_xy=M.K_MEAN, K_x=M.K_X, K_y=M.K_Y, tau_xy=M.TAU_XY, K_z=M.K_Z, tau_z=M.TAU_Z, K_w=M.K_W,
              L_u=M.L_U, L_v=M.L_V)
    flights = ((VALID, VALID / "sent.csv", "validation flight (slow doublets)"),
               (HUNT4, HUNT4 / "sent.csv", "Dec 4 hunt (dashes up to 1 m/s)"))
    fig, axs = plt.subplots(1, 2, figsize=(7.3, 2.6), sharey=True)
    edges = np.arange(0, 5.01, 0.25)
    mid = (edges[:-1] + edges[1:]) / 2
    for a, (f, sent, title) in zip(axs, flights):
        R, ev = replay_events(f, sent)
        rows, _ = R.replay(ev, 5.0, 12.0, kw)
        q = lambda col, p: np.array([np.percentile(rows[(rows[:, 0] >= lo) & (rows[:, 0] < hi), col], p) * 100
                                     for lo, hi in zip(edges[:-1], edges[1:])])
        a.fill_between(mid, q(1, 25), q(1, 75), color=C["ekf"], alpha=0.15, lw=0)
        a.plot(mid, q(1, 50), color=C["ekf"], lw=1.5, label="EKF error (median, IQR)")
        a.plot(mid, q(2, 50), color=C["mute"], lw=1.2, ls=(0, (4, 2)), label="last known pose")
        a.plot(mid, q(3, 50), color=C["ekf"], lw=1.0, ls=":", label=r"EKF $\sigma_{xy}$")
        a.axhline(12, color=C["grey"], lw=0.6)
        a.set_title(title, loc="left")
        a.set_xlabel("time without markers [s]")
        a.set_xlim(0, 5)
        print(title, "n hidden", len(rows))
    axs[0].set_ylabel("horizontal error [cm]")
    axs[0].text(0.1, 13, "hold off above 12 cm", fontsize=7, color=C["mute"])
    axs[1].legend(loc="upper left", fontsize=7.2)
    fig.tight_layout(w_pad=0.8)
    save(fig, "fig_ekf_blackout.png")


# ------------------------------------------------------------------ latency, Dec 3 vs Dec 4
def flying(T):
    return T[T.flying.astype(str) == "True"]


def fig_latency():
    fig, (a, b) = plt.subplots(1, 2, figsize=(7.3, 2.5), gridspec_kw={"width_ratios": [1.45, 1]})
    for folder, lab, col in ((HUNT3, "Dec 3 (before)", C["red"]), (HUNT4, "Dec 4 (after)", C["tello"])):
        T = flying(pd.read_csv(folder / "telemetry.csv", low_memory=False))
        age = pd.to_numeric(T.video_age, errors="coerce").replace(np.inf, np.nan)
        a.plot(T.t - T.t.iloc[0], age.clip(lower=0.01), color=col, lw=0.9, label=lab)
        P = pd.read_csv(folder / "poses.csv")
        gaps = np.sort(np.diff(P.t.values))
        b.plot(gaps, 1 - np.arange(len(gaps)) / len(gaps), color=col, lw=1.2,
               label=f"{lab}: longest {gaps[-1]:.2f} s")
    a.set_yscale("log")
    for lvl, txt in ((1.0, "hover"), (5.0, "land")):
        a.axhline(lvl, color=C["mute"], ls="--", lw=0.7)
        a.text(76, lvl * 1.12, f"{lvl:.0f} s without image: {txt}", fontsize=7, color=C["mute"], ha="right")
    a.set_xlabel("time in flight [s]")
    a.set_ylabel("time since last camera image [s]")
    a.legend(loc="center right", fontsize=7.5)
    b.set_xscale("log")
    b.set_yscale("log")
    b.set_xlabel("gap between two marker poses [s]")
    b.set_ylabel("fraction of gaps longer")
    b.legend(loc="upper right", fontsize=7)
    fig.tight_layout(w_pad=1.2)
    save(fig, "fig_latency.png")


FIGS = {"ident": fig_ident, "valid": fig_validation, "map": fig_map, "dashes": fig_dashes,
        "map7": fig_map7, "dashes7": fig_dashes7,
        "ekf": fig_ekf_blackout, "latency": fig_latency}

if __name__ == "__main__":
    for name in sys.argv[1:] or FIGS:
        FIGS[name]()
