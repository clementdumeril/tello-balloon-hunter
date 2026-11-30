"""
Capture checkerboard photos from a webcam for camera calibration.

Run from the repo root (or tools/):
    python3 tools/capture_calib_photos.py --cols 8 --rows 6 --square 0.025

Controls:
    s : save current frame as PNG
    q : quit and print calibration command
"""
import argparse
from pathlib import Path

import cv2

from common import TOOLS_DIR

REPO_ROOT = TOOLS_DIR.parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=0, help="webcam index (default: 0)")
    ap.add_argument("--width", type=int, default=1280, help="frame width in pixels")
    ap.add_argument("--height", type=int, default=720, help="frame height in pixels")
    ap.add_argument("--cols", type=int, default=8, help="inner corners across")
    ap.add_argument("--rows", type=int, default=6, help="inner corners down")
    ap.add_argument("--square", type=float, default=0.025, help="square size in meters")
    ap.add_argument(
        "--out-dir",
        type=str,
        default=None,
        help="output folder for saved images (default: <repo_root>/captures/calib_<W>x<H>)",
    )
    args = ap.parse_args()

    out_dir = (
        Path(args.out_dir)
        if args.out_dir is not None
        else REPO_ROOT / "captures" / f"calib_{args.width}x{args.height}"
    )
    out_dir.mkdir(parents=True, exist_ok=True)

    cap = cv2.VideoCapture(args.camera)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)

    if not cap.isOpened():
        raise RuntimeError(f"Could not open webcam at index {args.camera}")

    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f"Webcam opened at {actual_w}x{actual_h}. Saving PNGs to: {out_dir}")
    print("Move and tilt the checkerboard across center, edges, and corners.")
    print("Press 's' to save a photo (aim for 15-25 sharp frames), 'q' to quit.")

    saved_count = 0
    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                continue

            display = frame.copy()
            cv2.putText(
                display,
                f"Saved: {saved_count} | 's': save | 'q': quit",
                (15, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.75,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )
            cv2.imshow("Checkerboard Capture", display)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("s"):
                filename = out_dir / f"calib_{saved_count:02d}.png"
                cv2.imwrite(str(filename), frame)
                saved_count += 1
                print(f"Saved {filename} ({saved_count} total)")
            elif key == ord("q"):
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()

    print(f"\nDone. Saved {saved_count} images to {out_dir}")
    print("Next, run calibration with:")
    print(
        f"  python3 {TOOLS_DIR / 'calibrate_webcam.py'} {out_dir} "
        f"--cols {args.cols} --rows {args.rows} --square {args.square}"
    )


if __name__ == "__main__":
    main()