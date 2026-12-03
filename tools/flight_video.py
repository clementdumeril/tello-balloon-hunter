"""Video of a recorded flight: the room in 3D with the drone and the balloons, the drone camera, the Logitech.

    tello.bat video                                  (Windows: the last flight, then opens the video)
    python3 tools/flight_video.py [session] [--out flight.mp4] [--start S --end S] [--fps 15]   (WSL)

Made AFTER the flight from ~/tello_ws/sessions/<time>/ (session_recorder): nothing heavy runs while the drone flies
(Dec 3: RViz took 3 to 4 of the 8 cores). The viewpoint is fixed, so the room is drawn once.
The drone is drawn where the EKF THINKS it is: orange = trusted, grey = not trusted (no markers for a while).
"""
import argparse
import bisect
import csv
import math
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
SESSIONS = Path.home() / "tello_ws/sessions"
SCAN = Path.home() / "tello_ws/room_scan/room_map.obj"
W, H = 1280, 720
VW = 800                       # width of the 3D view; the camera pictures are on the right
EYE, TARGET, FOV = np.array([4.6, 6.6, 5.0]), np.array([0.1, 1.45, 1.05]), 38.0
TRUST = 0.15                   # m: EKF sigma above which the missions do not trust the position
COLOURS = {"red": (40, 40, 230), "blue": (230, 110, 40)}


def rows(path):
    if not path.exists():
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return math.nan


# ------------------------------------------------------------------ the fixed 3D view
class View:
    def __init__(self):
        z = TARGET - EYE
        z /= np.linalg.norm(z)
        x = np.cross(z, [0, 0, 1.0])
        x /= np.linalg.norm(x)
        self.R = np.stack([x, np.cross(z, x), z])      # camera axes: right, down, forward
        self.f = VW / 2 / math.tan(math.radians(FOV / 2))

    def project(self, P):
        c = (np.atleast_2d(P) - EYE) @ self.R.T
        d = np.maximum(c[:, 2], 0.05)
        return np.stack([VW / 2 + self.f * c[:, 0] / d, H / 2 + self.f * c[:, 1] / d], 1), c[:, 2]

    def pt(self, P):
        uv, _ = self.project(P)
        return int(np.clip(uv[0, 0], -5000, 5000)), int(np.clip(uv[0, 1], -5000, 5000))

    def line(self, img, A, B, col, w=1):
        cv2.line(img, self.pt(A), self.pt(B), col, w, cv2.LINE_AA)


def rotation(q):
    x, y, z, w = np.array(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def draw_scan(img, view, obj, x_cut, y_cut):
    """The room scan, far triangles first; the two walls on our side and the ceiling are left out."""
    V, T, F = [], [], []
    for ln in obj.read_text().splitlines():
        s = ln.split()
        if not s:
            continue
        if s[0] == "v":
            V.append([float(a) for a in s[1:4]])
        elif s[0] == "vt":
            T.append([float(a) for a in s[1:3]])
        elif s[0] == "f":
            F.append([[int(i) for i in a.split("/")[:2]] for a in s[1:4]])
    V, T, F = np.array(V), np.array(T), np.array(F) - 1
    tex = cv2.imread(str(obj.with_name("room_texture.jpg")))
    P = V[F[:, :, 0]]
    c = P.mean(1)
    keep = (c[:, 0] < x_cut) & (c[:, 1] < y_cut) & (c[:, 2] < 2.65)
    P, uvt, c = P[keep], T[F[keep][:, :, 1]].mean(1), c[keep]
    th, tw = tex.shape[:2]
    col = tex[np.clip(((1 - uvt[:, 1]) * th).astype(int), 0, th - 1), np.clip((uvt[:, 0] * tw).astype(int), 0, tw - 1)]
    col = (col * 0.6).astype(int)      # darker: the drone and the balloons stand out
    uv, _ = view.project(P.reshape(-1, 3))
    uv = np.round(uv).astype(np.int32).reshape(-1, 3, 2)
    for k in np.argsort(-np.linalg.norm(c - EYE, axis=1)):
        cv2.fillConvexPoly(img, uv[k], col[k].tolist())


def draw_markers(img, view, cfg):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg.get("dictionary", "DICT_6X6_50")))
    for m in cfg["markers"]:
        R, t = rotation(m["q"]), np.array([m["x"], m["y"], m["z"]])
        if np.dot(R[:, 2], EYE - t) <= 0:
            continue                    # seen from behind: a wall on our side
        h = float(m.get("size", cfg["marker_size"])) / 2 * 1.25   # 1.25: the white border
        uv, _ = view.project(t + np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]]) @ R.T)
        make = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
        pic = cv2.copyMakeBorder(make(d, int(m["id"]), 96), 12, 12, 12, 12, cv2.BORDER_CONSTANT, value=255)
        s = pic.shape[0]
        M = cv2.getPerspectiveTransform(np.float32([[0, 0], [s, 0], [s, s], [0, s]]), uv.astype(np.float32))
        warp = cv2.warpPerspective(pic, M, (VW, H), flags=cv2.INTER_AREA)
        mask = cv2.warpPerspective(np.full_like(pic, 255), M, (VW, H))
        img[mask > 127] = cv2.cvtColor(warp, cv2.COLOR_GRAY2BGR)[mask > 127]


def room(view, cfg, ext, scan):
    img = np.full((H, VW, 3), (34, 29, 26), np.uint8)
    P = np.array([[m["x"], m["y"], m["z"]] for m in cfg["markers"]])
    (x0, y0), (x1, y1) = P[:, :2].min(0), P[:, :2].max(0)
    if scan and SCAN.exists():
        draw_scan(img, view, SCAN, x1 - 0.35, y1 - 0.35)
    for x in np.arange(math.ceil(x0 * 2) / 2, x1, 0.5):
        view.line(img, [x, y0, 0], [x, y1, 0], (75, 70, 66))
    for y in np.arange(math.ceil(y0 * 2) / 2, y1, 0.5):
        view.line(img, [x0, y, 0], [x1, y, 0], (75, 70, 66))
    draw_markers(img, view, cfg)
    if ext:                              # the Logitech: its 4 view edges
        R, C = np.array(ext["R_cam_to_map"], float), np.array(ext["C_map"], float)
        e = [C + R @ np.array([a, b, 1.0]) * 0.3 for a, b in ((-.6, -.35), (.6, -.35), (.6, .35), (-.6, .35))]
        for k in range(4):
            view.line(img, C, e[k], (220, 200, 90), 2)
            view.line(img, e[k], e[(k + 1) % 4], (220, 200, 90), 2)
        cv2.putText(img, "Logitech", view.pt(C + [0, 0, 0.2]), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (220, 200, 90), 1, cv2.LINE_AA)
    return img


# ------------------------------------------------------------------ the recorded flight
class Flight:
    def __init__(self, d):
        self.dir = d
        tel = rows(d / "telemetry.csv")
        if not tel:
            raise SystemExit(f"{d}: no telemetry, nothing to show")
        self.tel = tel
        self.tel_t = [num(r["t"]) for r in tel]
        self.t0 = num(tel[0]["stamp"]) - self.tel_t[0]      # wall clock of the start of the recording
        e = rows(d / "ekf.csv")
        self.E = np.array([[num(r["t"]) - self.t0, num(r["x"]), num(r["y"]), num(r["z"]), num(r["sigma_xy"]),
                            num(r.get("yaw"))] for r in e]).reshape(-1, 6)
        # recordings before Dec 3 have no EKF heading: the ArUco one
        p = [(num(r["t"]), math.radians(num(r["yaw_deg"]))) for r in rows(d / "poses.csv")]
        self.yaw_t, self.yaw = [a for a, _ in p], [b for _, b in p]
        self.pics = {n: self.pictures(n) for n in ("frames", "logitech")}
        self.balloons = [(num(r["t"]), r) for r in rows(d / "balloons.csv")]
        self.bal_t = [t for t, _ in self.balloons]
        self.log = self.mission_log()

    def pictures(self, name):
        f = sorted((float(p.stem), p) for p in (self.dir / name).glob("*.jpg"))
        return [a for a, _ in f], [b for _, b in f]

    def mission_log(self):
        """Messages of the missions that ran during this recording."""
        out, end = [], self.t0 + self.tel_t[-1]
        for f in self.dir.parent.glob("*/mission.csv"):
            out += [(num(r["t"]) - self.t0, r["text"].strip()) for r in rows(f) if self.t0 <= num(r["t"]) <= end]
        return sorted(out)

    def window(self):
        """From 3 s before the takeoff to 4 s after the landing (no flight: the whole recording)."""
        fly = [t for t, r in zip(self.tel_t, self.tel) if r.get("flying") == "True"]
        if not fly:
            return self.tel_t[0], self.tel_t[-1]
        return max(self.tel_t[0], fly[0] - 3), min(self.tel_t[-1], fly[-1] + 4)

    def at(self, ts, t):
        k = bisect.bisect_right(ts, t) - 1
        return k if k >= 0 else None

    def pose(self, t):
        """(position, sigma, yaw or None) at t, or None when the EKF gave nothing in the last second."""
        k = self.at(self.E[:, 0], t) if len(self.E) else None
        if k is None or t - self.E[k, 0] > 1.0:
            return None
        yaw = self.E[k, 5]
        if math.isnan(yaw):
            j = self.at(self.yaw_t, t)
            yaw = self.yaw[j] if j is not None else None
        return self.E[k, 1:4], self.E[k, 4], yaw


def draw_drone(img, view, p, yaw, ok):
    col = (40, 160, 255) if ok else (150, 150, 150)
    view.line(img, p, [p[0], p[1], 0], (120, 120, 120))            # its height
    cv2.circle(img, view.pt([p[0], p[1], 0]), 3, (120, 120, 120), -1, cv2.LINE_AA)
    a = yaw if yaw is not None else 0.0
    R = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    for bx, by in ((.07, .07), (.07, -.07), (-.07, .07), (-.07, -.07)):
        tip = p + R @ [bx, by, 0]
        view.line(img, p, tip, col, 3)
        ring = [view.pt(tip + [.045 * math.cos(b), .045 * math.sin(b), 0.02]) for b in np.linspace(0, 2 * math.pi, 14)]
        cv2.polylines(img, [np.array(ring, np.int32)], True, col, 2, cv2.LINE_AA)
    if yaw is not None:                                            # what its camera looks at (55.6 x 43 deg)
        e = [p + R @ np.array([1, s * .527, u * .394]) * 0.55 for s, u in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
        for k in range(4):
            view.line(img, p, e[k], (90, 220, 120))
            view.line(img, e[k], e[(k + 1) % 4], (90, 220, 120))


def panel(img, x, y, w, h, title, pics, flight, t, cache):
    cv2.rectangle(img, (x, y), (x + w - 1, y + h - 1), (20, 17, 15), -1)
    ts, files = pics
    k = flight.at(ts, t)
    note = "not recorded" if not ts else "no image yet"
    if k is not None:
        if cache.get(title, (None,))[0] != k:
            cache[title] = (k, cv2.imread(str(files[k])))
        pic, age = cache[title][1], t - ts[k]
        if pic is not None:
            s = min(w / pic.shape[1], h / pic.shape[0])
            pic = cv2.resize(pic, (int(pic.shape[1] * s), int(pic.shape[0] * s)), interpolation=cv2.INTER_AREA)
            if age > 2.0:
                pic = (pic * 0.35).astype(np.uint8)
            ox, oy = x + (w - pic.shape[1]) // 2, y + (h - pic.shape[0]) // 2
            img[oy:oy + pic.shape[0], ox:ox + pic.shape[1]] = pic
            note = f"no new image for {age:.0f} s" if age > 2.0 else ""
    cv2.rectangle(img, (x, y), (x + w, y + 22), (20, 17, 15), -1)
    cv2.putText(img, title + (f"  ({note})" if note else ""), (x + 8, y + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.48,
                (90, 170, 255) if note else (230, 230, 230), 1, cv2.LINE_AA)


def frame(base, view, fl, t, start, cache):
    img = np.zeros((H, W, 3), np.uint8)
    v = base.copy()
    if len(fl.E):                       # the last 20 s of the path
        sel = fl.E[(fl.E[:, 0] > max(start, t - 20)) & (fl.E[:, 0] <= t)]
        sel = sel[::max(1, len(sel) // 400)]
        if len(sel) > 1:
            uv, _ = view.project(sel[:, 1:4])
            uv = np.clip(uv, -5000, 5000).astype(int)
            for a, b, s in zip(uv, uv[1:], sel[1:, 4]):
                cv2.line(v, tuple(map(int, a)), tuple(map(int, b)), (40, 160, 255) if s <= TRUST else (130, 130, 130), 2, cv2.LINE_AA)
    k = fl.at(fl.bal_t, t)
    if k is not None and t - fl.bal_t[k] < 1.0:
        r = fl.balloons[k][1]
        for c, col in COLOURS.items():
            if r.get(f"{c}_x"):
                P = np.array([num(r[f"{c}_{a}"]) for a in "xyz"])
                rad = int(view.f * num(r["diameter"]) / 2 / max(view.project(P)[1][0], 0.1))
                stale = r.get(f"{c}_stale") == "1"
                cv2.circle(v, view.pt(P), max(rad, 3), col, 1 if stale else -1, cv2.LINE_AA)
    p = fl.pose(t)
    if p is not None:
        draw_drone(v, view, p[0], p[2], p[1] <= TRUST)
    img[:, :VW] = v
    panel(img, VW, 0, W - VW, 360, "Drone camera", fl.pics["frames"], fl, t, cache)
    panel(img, VW, 360, W - VW, 270, "Logitech", fl.pics["logitech"], fl, t, cache)
    x = VW + 12
    txt = lambda s, y, col=(230, 230, 230), z=0.5: cv2.putText(img, s, (x, y), cv2.FONT_HERSHEY_SIMPLEX, z, col, 1, cv2.LINE_AA)  # noqa: E731
    tel = fl.tel[fl.at(fl.tel_t, t) or 0]
    if p is None or p[1] > TRUST:
        txt("Position: NOT TRUSTED (no markers)", 655, (90, 170, 255))
    else:
        txt(f"Position: x {p[0][0]:+.2f}  y {p[0][1]:+.2f}  z {p[0][2]:.2f} m", 655)
    txt(f"Battery {tel.get('bat')} %    {tel.get('temph')} C    video {tel.get('video_fps')} images/s", 680)
    txt("Flying" if tel.get("flying") == "True" else "On the ground", 705)
    cv2.rectangle(img, (0, 0), (VW, 30), (20, 17, 15), -1)
    cv2.putText(img, f"{t - start:5.1f} s   {fl.dir.name}", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 230, 230), 1, cv2.LINE_AA)
    said = [s for a, s in fl.log if a <= t and s][-3:]
    for k, s in enumerate(said):
        y = H - 14 - 22 * (len(said) - 1 - k)
        cv2.rectangle(img, (0, y - 16), (VW, y + 6), (20, 17, 15), -1)
        cv2.putText(img, s[:105], (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (200, 235, 255), 1, cv2.LINE_AA)
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session", nargs="?", help="session folder or its name (default: the last recording)")
    ap.add_argument("--out", help="mp4 to write (default: logs/videos/<session>.mp4)")
    ap.add_argument("--start", type=float, help="s since the start of the recording (default: just before the takeoff)")
    ap.add_argument("--end", type=float)
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--no-scan", action="store_true", help="markers and floor grid only, without the room scan")
    a = ap.parse_args()
    if a.session:
        d = Path(a.session) if Path(a.session).is_dir() else SESSIONS / a.session
    else:
        found = sorted(p for p in SESSIONS.glob("20*_*") if (p / "telemetry.csv").exists())
        if not found:
            raise SystemExit(f"no recording in {SESSIONS}")
        d = found[-1]
    fl = Flight(d)
    start, end = fl.window()
    start, end = a.start if a.start is not None else start, a.end if a.end is not None else end
    if end - start <= 0:
        raise SystemExit("nothing between --start and --end")
    conf = lambda n: d / n if (d / n).exists() else REPO / "config" / n  # noqa: E731
    cfg = yaml.safe_load(conf("markers.yaml").read_text())
    ext = yaml.safe_load(conf("ext_camera.yaml").read_text()) if conf("ext_camera.yaml").exists() else None
    if not (d / "markers.yaml").exists():
        print("old recording: the room is drawn with TODAY's marker map and Logitech position")
    out = Path(a.out) if a.out else REPO / "logs" / "videos" / f"{d.name}.mp4"
    out.parent.mkdir(parents=True, exist_ok=True)
    view = View()
    base = room(view, cfg, ext, not a.no_scan)
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{W}x{H}",
                           "-r", str(a.fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", str(out)],
                          stdin=subprocess.PIPE)
    n, cache = int((end - start) * a.fps), {}
    print(f"{d.name}: {end - start:.0f} s, {n} images ...", flush=True)
    for i in range(n):
        ff.stdin.write(frame(base, view, fl, start + i / a.fps, start, cache).tobytes())
    ff.stdin.close()
    if ff.wait() != 0:
        sys.exit("ffmpeg failed: no video")
    print(f"video: {out}")


if __name__ == "__main__":
    main()
