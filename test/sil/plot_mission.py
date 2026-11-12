"""Mission states, actuator commands and ground track (FRR-06). usage: python3 plot_mission.py out/<run> [ceiling_m] ["title"]"""

import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

MODES = ["BOOT", "STANDBY", "GUIDED", "CHUTE", "LANDED", "ARMED"]   # V2 enum order
SHADE = {1: "0.93", 5: "#e8e0f4", 2: "#dbe9f6", 3: "#fde2c8", 4: "#e3f1e3"}
ORDER = [0, 1, 5, 2, 3, 4]                                         # flight order, bottom to top
FIN_C = ["#1f6fb2", "#c0392b", "#2e8b57", "#8e44ad"]
EVT_C = {"release": "#8e44ad", "chute": "#e67e22", "landing": "#2e8b57"}
CHUTE_AGL = 100


def shade(ax, t, mode):
    edges = np.flatnonzero(np.diff(mode)) + 1
    for s, e in zip(np.r_[0, edges], np.r_[edges, len(t) - 1]):
        c = SHADE.get(int(mode[s]))
        if c:
            ax.axvspan(t[s], t[e], color=c, lw=0)


def first(t, cond):
    i = np.flatnonzero(cond)
    return t[i[0]] if len(i) else np.nan


def main():
    d = sys.argv[1]
    ceiling = float(sys.argv[2]) if len(sys.argv) > 2 else 500
    title = sys.argv[3] if len(sys.argv) > 3 else ""
    D = np.genfromtxt(f"{d}/truth.csv", delimiter=",", names=True)
    t, md, alt, N, E = D["t"], D["mode"].astype(int), D["alt"], D["north"], D["east"]
    t_arm, t_cut = first(t, md == 5), first(t, D["pin_tether"] > 0)
    t_chute, t_land = first(t, D["pin_para"] > 0), first(t, md == 4)
    a_chute = np.interp(t_chute, t, alt)
    i_rel = np.flatnonzero(md == 2)[0]
    i_chute = np.flatnonzero(t >= t_chute)[0]
    evts = {"release": i_rel, "chute": i_chute, "landing": len(t) - 1}

    fig, ax = plt.subplots(2, 3, figsize=(19, 10))

    # top row: whole mission
    a = ax[0, 0]
    shade(a, t, md)
    a.plot(t, alt, "k", lw=2, label="true altitude")
    a.plot(t, D["v2_agl"], color="#1f6fb2", lw=1, label="V2 altitude AGL (GPS)")
    a.axhline(ceiling, color="#8e44ad", ls="--", lw=1)
    a.text(t[0] + 5, ceiling - 45, f"ceiling {ceiling:.0f} m", color="#8e44ad", fontsize=9)
    a.axhline(CHUTE_AGL, color="#2e8b57", ls="--", lw=1)
    a.text(t[0] + 5, CHUTE_AGL + 15, f"chute target {CHUTE_AGL} m", color="#2e8b57", fontsize=9)
    for tt, txt, off in [(t_arm, "armed", (-70, 15)), (t_cut, "tether cut", (-90, -25)),
                         (t_chute, f"chute at {a_chute:.0f} m", (-110, 15))]:
        a.annotate(txt, (tt, np.interp(tt, t, alt)), xytext=off, textcoords="offset points",
                   arrowprops=dict(arrowstyle="->"), fontsize=9)
    a.set_xlim(t[0], t[-1]); a.set_xlabel("time since boot (s)"); a.set_ylabel("m")
    a.legend(loc="center left", fontsize=8)
    a.set_title("Altitude (grey STANDBY, purple ARMED, blue GUIDED,\norange CHUTE, green LANDED)")

    a = ax[0, 1]
    lvl = np.array([ORDER.index(m) for m in md])
    a.step(t, lvl, where="post", color="k", lw=1.5)
    a.set_yticks(range(len(ORDER))); a.set_yticklabels([MODES[m] for m in ORDER])
    a.set_xlim(t[0], t[-1]); a.set_xlabel("time since boot (s)"); a.grid(axis="y", color="0.85")
    a.set_title("Mode sequence")

    a = ax[0, 2]
    a.plot(E, N, "k", lw=1.5)
    a.plot(0, 0, "k^", ms=10, label="launch")
    for k, i in evts.items():
        a.plot(E[i], N[i], "o", color=EVT_C[k], ms=8, label=f"{k}: N {N[i]:.0f}, E {E[i]:.0f} m")
    span = max(np.abs(N).max(), np.abs(E).max(), 10) * 1.15
    a.set_xlim(-span, span); a.set_ylim(-span, span); a.set_aspect("equal")
    a.set_xlabel("east (m)"); a.set_ylabel("north (m)"); a.grid(color="0.9")
    a.legend(loc="lower right", fontsize=8); a.set_title("Ground track from the launch point")

    # bottom row: drift profile, then the drop
    a = ax[1, 0]
    h = np.hypot(N, E)
    a.plot(h, alt, "k", lw=1.5)
    for k, i in evts.items():
        a.plot(h[i], alt[i], "o", color=EVT_C[k], ms=8, label=k)
    a.set_xlabel("horizontal distance from launch (m)"); a.set_ylabel("altitude (m)")
    a.grid(color="0.9"); a.legend(loc="upper right", fontsize=8)
    a.set_title("Side profile: drift vs altitude")

    w = (t > t_cut - 3) & (t < t_land + 3)
    a = ax[1, 1]
    shade(a, t[w], md[w])
    for i in range(4):
        a.plot(t[w], D[f"fc{i+1}"][w], color=FIN_C[i], lw=1.2, label=f"fin {i+1}")
        a.plot(t[w], D[f"fa{i+1}"][w], color=FIN_C[i], lw=0.8, ls=":")
    a.axhline(45, color="0.5", ls=":", lw=1); a.axhline(-45, color="0.5", ls=":", lw=1)
    a.set_ylim(-50, 50); a.set_ylabel("deg"); a.set_xlim(t[w][0], t[w][-1]); a.set_xlabel("time since boot (s)")
    a.legend(loc="upper left", fontsize=8, ncol=4)
    a.set_title("Fin commands (solid sent, dotted simulated servo, +-45 limit)")

    a = ax[1, 2]
    a.step(t[w], D["pin_tether"][w] + 1.2, where="post", color="#8e44ad", label="tether pin (GPIO14)")
    a.step(t[w], D["pin_para"][w], where="post", color="#e67e22", label="chute pin (GPIO12)")
    a.set_yticks([]); a.set_xlim(t[w][0], t[w][-1]); a.set_xlabel("time since boot (s)")
    a.legend(loc="center right", fontsize=8); a.set_title("Cutdown pins (turned off by esp_timer)")

    if title:
        fig.suptitle(title, fontsize=16, fontweight="bold")
    fig.tight_layout()
    fig.savefig(f"{d}/mission.png", dpi=100)
    print(f"wrote {d}/mission.png")


if __name__ == "__main__":
    main()
