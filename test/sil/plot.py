"""Plot a SIL run. usage: python3 plot.py out/<scenario> [--show]"""

import sys
import numpy as np
import matplotlib
if "--show" not in sys.argv:
    matplotlib.use("Agg")
import matplotlib.pyplot as plt

MODES = ["BOOT", "STANDBY", "GUIDED", "CHUTE", "LANDED"]
SHADE = {1: "0.92", 2: "#dbe9f6", 3: "#fde2c8"}


def shade_modes(ax, t, mode):
    edges = np.flatnonzero(np.diff(mode)) + 1
    starts = np.r_[0, edges]
    ends = np.r_[edges, len(t) - 1]
    for s, e in zip(starts, ends):
        c = SHADE.get(int(mode[s]))
        if c:
            ax.axvspan(t[s], t[e], color=c, lw=0)


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if not args:
        print(__doc__)
        return 1
    d = args[0]
    D = np.genfromtxt(f"{d}/truth.csv", delimiter=",", names=True)
    t, mode = D["t"], D["mode"].astype(int)

    fig, ax = plt.subplots(5, 1, figsize=(10, 13), sharex=True)

    for a, k, c in zip(["roll", "pitch", "yaw"], ["roll", "pitch", "yaw"], ["C0", "C3", "C2"]):
        ax[0].plot(t, D[k], c, lw=1.2, label=f"{a} true")
        ax[0].plot(t, D["meas_" + k], c, lw=0.8, ls="--", label=f"{a} imu")
    ax[0].set_ylabel("deg from trim")
    ax[0].set_title("Attitude: true vs what the flight code sees")
    ax[0].legend(ncol=3, fontsize=8)

    ax[1].plot(t, D["p"], "C0", lw=1, label="p")
    ax[1].plot(t, D["q"], "C3", lw=1, label="q")
    ax[1].plot(t, D["r"], "C2", lw=1, label="r")
    ax[1].set_ylabel("deg/s")
    ax[1].set_title("Body rates")
    ax[1].legend(ncol=3, fontsize=8)

    for i in range(4):
        ax[2].plot(t, D[f"fc{i+1}"], f"C{i}", lw=0.8, ls="--")
        ax[2].plot(t, D[f"fa{i+1}"], f"C{i}", lw=1.2, label=f"fin {i+1}")
    for y in (45, -45):
        ax[2].axhline(y, c="k", ls=":", lw=0.7)
    ax[2].set_ylabel("deg")
    ax[2].set_title("Fins: commanded (dashed) vs actual")
    ax[2].legend(ncol=4, fontsize=8)

    ax[3].plot(t, D["alt"], "k", lw=1.2)
    ax[3].set_ylabel("alt (m)")
    a2 = ax[3].twinx()
    a2.plot(t, D["qbar"], "C1", lw=1)
    a2.set_ylabel("qbar (Pa)", color="C1")
    ax[3].set_title("Altitude and dynamic pressure")

    ax[4].plot(t, D["alpha"], "C0", lw=1, label="alpha")
    ax[4].plot(t, D["beta"], "C3", lw=1, label="beta")
    ax[4].set_ylabel("deg")
    ax[4].set_xlabel("time since boot (s)")
    ax[4].set_title("Flow angles")
    ax[4].legend(ncol=2, fontsize=8)

    for a in ax:
        shade_modes(a, t, mode)
        a.grid(True, lw=0.3)
    fig.suptitle(f"{d}   grey=STANDBY  blue=GUIDED  orange=CHUTE", fontsize=10)
    fig.tight_layout()
    fig.savefig(f"{d}/plot.png", dpi=110)

    fig2, ax2 = plt.subplots(figsize=(5, 5))
    ax2.plot(D["east"], D["north"], "k", lw=1)
    ax2.plot(D["east"][0], D["north"][0], "go", label="release")
    ax2.plot(D["east"][-1], D["north"][-1], "rx", label="impact")
    ax2.set_xlabel("east (m)")
    ax2.set_ylabel("north (m)")
    ax2.set_aspect("equal", "datalim")
    ax2.set_title("Ground track")
    ax2.legend(fontsize=8)
    ax2.grid(True, lw=0.3)
    fig2.tight_layout()
    fig2.savefig(f"{d}/track.png", dpi=110)

    print(f"wrote {d}/plot.png {d}/track.png")
    if "--show" in sys.argv:
        plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())
