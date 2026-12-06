"""Shared figure style for the project page: Computer Modern text, white background, the page's colours."""
import os
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
SITE = HERE.parent
MEDIA = SITE / "media"
REPO = SITE.parent / "tello-balloon-hunter"
# flight sessions: ~/tello_ws/sessions in WSL, or a copy given by TBH_DATA
DATA = Path(os.environ.get("TBH_DATA", r"\\wsl.localhost\Ubuntu-24.04\home\qltus\tello_ws\sessions"))

for p in (REPO / "src" / "tello_driver", REPO / "src" / "aruco_localization"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

C = {
    "tello": "#23853f",   # the drone / its estimate
    "ekf": "#d06f00",     # EKF
    "cam": "#0b84a8",     # Logitech camera
    "red": "#d1342f",     # balloon
    "ink": "#0e0f11",
    "mute": "#62666e",
    "grey": "#a4a8b0",
    "line": "#e3e3e7",
}

plt.rcParams.update({
    "font.family": "serif",
    "font.serif": ["cmr10"],
    "mathtext.fontset": "cm",
    "axes.formatter.use_mathtext": True,
    "font.size": 9,
    "axes.titlesize": 9.5,
    "axes.labelsize": 9,
    "legend.fontsize": 8,
    "xtick.labelsize": 8,
    "ytick.labelsize": 8,
    "axes.edgecolor": "#55585e",
    "axes.labelcolor": C["ink"],
    "axes.linewidth": 0.7,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "axes.grid": True,
    "grid.color": C["line"],
    "grid.linewidth": 0.6,
    "xtick.color": "#55585e",
    "ytick.color": "#55585e",
    "xtick.major.width": 0.6,
    "ytick.major.width": 0.6,
    "legend.frameon": False,
    "lines.linewidth": 1.3,
    "figure.facecolor": "white",
    "axes.facecolor": "white",
    "savefig.facecolor": "white",
    "savefig.dpi": 220,
    "savefig.bbox": "tight",
    "savefig.pad_inches": 0.04,
})


def save(fig, name):
    MEDIA.mkdir(exist_ok=True)
    out = MEDIA / name
    fig.savefig(out)
    plt.close(fig)
    print("wrote", out)
