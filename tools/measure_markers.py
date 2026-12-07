#!/usr/bin/env python3
"""Re-measure the wall markers with the fixed external (Logitech) camera. Nothing is written to config/.

    python tools/measure_markers.py --cam 0 [--frames 60]

1. average each marker's corners over `frames` images (fixed camera);
2. for EACH marker, solve the camera (intrinsics + pose) from all the OTHER markers (ext_camera.solve, which also
   drops markers that disagree), so a moved marker cannot bias its own measurement;
3. on-wall fit: keep the marker on its wall plane and its orientation from the map, find the in-plane shift
   (horizontal along the wall, vertical) that best reprojects its 4 corners.
Prints the shift of every marker in view and writes logs/marker_remeasure.yaml (proposed positions).
"""
import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cv2  # noqa: E402
import ext_camera as E  # noqa: E402

REPO = E.REPO


def project(K, D, R, C, P):
    rv, _ = cv2.Rodrigues(R)
    return cv2.projectPoints(P.astype(np.float64), rv, -R @ C, K, D)[0].reshape(-1, 2)


def on_wall_fit(cam, mk, corners_px):
    """In-plane shift (along the wall, up) of the marker that best reprojects its corners: Gauss-Newton, 2 unknowns."""
    u = mk.R[:, 0]   # marker x (along the wall)
    v = mk.R[:, 1]   # marker y (up)
    s = np.zeros(2)
    for _ in range(10):
        P = mk.corners_map() + s[0] * u + s[1] * v
        r = (project(cam["K"], cam["D"], cam["R"], cam["C"], P) - corners_px).ravel()
        J = np.zeros((8, 2))
        for k, d in enumerate((u, v)):
            J[:, k] = ((project(cam["K"], cam["D"], cam["R"], cam["C"], P + 1e-4 * d) - corners_px).ravel() - r) / 1e-4
        step = np.linalg.lstsq(J, -r, rcond=None)[0]
        s += step
        if np.linalg.norm(step) < 1e-5:
            break
    P = mk.corners_map() + s[0] * u + s[1] * v
    err_after = float(np.linalg.norm(project(cam["K"], cam["D"], cam["R"], cam["C"], P) - corners_px, axis=1).mean())
    err_before = float(np.linalg.norm(project(cam["K"], cam["D"], cam["R"], cam["C"], mk.corners_map()) - corners_px,
                                      axis=1).mean())
    return s, err_before, err_after


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--frames", type=int, default=60)
    a = ap.parse_args()
    _, markers = E.load_marker_map(REPO / "config" / "markers.yaml")
    dict_name = yaml.safe_load(open(REPO / "config" / "markers.yaml"))["dictionary"]
    cap = E.open_cam(a.cam)
    seen, img = E.detect_markers(cap, a.frames, dict_name)
    cap.release()
    h, w = img.shape[:2]
    cv2.imwrite(str(REPO / "logs" / "marker_remeasure.jpg"), img)
    known = sorted(i for i in seen if i in markers)
    print(f"{len(seen)} markers in view ({w}x{h}): {sorted(seen)}; in the map: {known}")
    out = {}
    print(f"{'id':>3} {'along wall':>10} {'up':>7} {'total':>7}   reproj before -> after   camera solved from")
    for i in known:
        others = {j: seen[j] for j in known if j != i}
        try:
            cam = E.solve(others, markers, (w, h), drop_max=6)
        except SystemExit as e:
            print(f"{i:3d} cannot solve the camera without it: {e}")
            continue
        s, eb, ea = on_wall_fit(cam, markers[i], seen[i])
        d = s[0] * markers[i].R[:, 0] + s[1] * markers[i].R[:, 1]
        new = markers[i].t + d
        out[i] = {"x": round(float(new[0]), 3), "y": round(float(new[1]), 3), "z": round(float(new[2]), 3),
                  "shift_cm": round(float(np.linalg.norm(s)) * 100, 1), "reproj_before_px": round(eb, 1),
                  "reproj_after_px": round(ea, 1), "camera_rms_px": round(float(cam["rms"]), 2),
                  "camera_markers": len(cam["ids"])}
        flag = "  <-- moved?" if np.linalg.norm(s) > 0.03 else ""
        print(f"{i:3d} {s[0]*100:+9.1f}cm {s[1]*100:+6.1f}cm {np.linalg.norm(s)*100:6.1f}cm   {eb:5.1f} -> {ea:4.1f} px"
              f"   {len(cam['ids'])} markers, rms {cam['rms']:.2f} px{flag}")
    (REPO / "logs").mkdir(exist_ok=True)
    (REPO / "logs" / "marker_remeasure.yaml").write_text(
        f"# tools/measure_markers.py {time.strftime('%Y-%m-%d %H:%M')}: proposed positions (on-wall fit), NOT applied\n"
        + yaml.safe_dump(out, sort_keys=True))
    print("written logs/marker_remeasure.yaml (config/markers.yaml unchanged); image logs/marker_remeasure.jpg")


if __name__ == "__main__":
    main()
