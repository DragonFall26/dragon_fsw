"""Full V2 flight overview. usage: python3 plot_flight.py out/<run>"""

import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

MODES = ["BOOT", "STANDBY", "GUIDED", "CHUTE", "LANDED", "ARMED"]   # V2 enum order
SHADE = {1: "0.93", 5: "#e8e0f4", 2: "#dbe9f6", 3: "#fde2c8", 4: "#e3f1e3"}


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
    D = np.genfromtxt(f"{d}/truth.csv", delimiter=",", names=True)
    t, md, alt = D["t"], D["mode"].astype(int), D["alt"]
    t_cut = first(t, D["pin_tether"] > 0)
    t_chute = first(t, D["pin_para"] > 0)
    a_chute = np.interp(t_chute, t, alt)

    fig, ax = plt.subplots(4, 1, figsize=(11, 13), gridspec_kw=dict(height_ratios=[1.2, 1.2, 1, 0.6]))

    # 1: whole flight
    a = ax[0]
    shade(a, t, md)
    a.plot(t, alt, "k", lw=2, label="true altitude")
    a.plot(t, D["v2_agl"], color="#1f6fb2", lw=1, label="V2 altitude AGL (GPS)")
    a.axhline(500, color="0.5", ls=":", lw=1)
    a.axhline(100, color="0.5", ls=":", lw=1)
    a.set_ylabel("m"); a.legend(loc="upper left", fontsize=9)
    a.set_title("V2 in the SIL: full flight (grey STANDBY, purple ARMED, blue GUIDED, orange CHUTE, green LANDED)")
    for tt, txt in [(first(t, md == 5), "armed"), (t_cut, "tether cut"), (t_chute, "chute")]:
        a.annotate(txt, (tt, np.interp(tt, t, alt)), xytext=(-60, 15), textcoords="offset points",
                   arrowprops=dict(arrowstyle="->"), fontsize=9)

    # 2: the drop
    a = ax[1]
    w = (t > t_cut - 2) & (t < t_chute + 6)
    shade(a, t[w], md[w])
    a.plot(t[w], alt[w], "k", lw=2, label="true altitude")
    a.plot(t[w], D["v2_h_est"][w], color="#c0392b", lw=1.5, label="V2 drop estimate (h_est)")
    a.plot(t[w], D["gps_alt"][w], color="#1f6fb2", lw=0.8, label="GPS altitude")
    a.axhline(100, color="#2e8b57", ls="--", lw=1.5)
    a.text(t[w][0] + 0.2, 106, "R1: chute at 100 m (layer 1)", color="#2e8b57", fontsize=9)
    a.plot(t_chute, a_chute, "o", color="#e67e22", ms=9)
    a.annotate(f"chute fired at {a_chute:.0f} m true\n(by the backup timer, layer 2)", (t_chute, a_chute),
               xytext=(15, 25), textcoords="offset points", fontsize=9, arrowprops=dict(arrowstyle="->"))
    a.set_ylabel("m"); a.legend(loc="upper right", fontsize=9); a.set_title("The drop, zoomed")

    # 3: accelerometer
    a = ax[2]
    shade(a, t[w], md[w])
    a.plot(t[w], D["acc_true"][w], "k", lw=1.5, label="true specific force")
    a.plot(t[w], D["v2_acc"][w], color="#1f6fb2", lw=0.8, label="what V2 reads (accMag)")
    a.axhline(3.0, color="#c0392b", ls="--", lw=1); a.text(t[w][-1] - 4, 3.6, "V2 free-fall threshold 3.0", color="#c0392b", fontsize=8)
    a.axhline(9.81, color="0.5", ls=":", lw=1)
    a.axhline(39.2, color="#8e44ad", ls=":", lw=1); a.text(t[w][-1] - 4, 41, "BNO055 +-4 g (not modelled)", color="#8e44ad", fontsize=8)
    pk = D["acc_true"][w].max()
    a.set_ylim(-2, max(45, pk * 1.1)); a.set_ylabel("m/s^2")
    a.set_title(f"Accelerometer: ~0 in free fall, back to 1 g at terminal speed, chute opening peak {pk:.0f} m/s^2 ({pk / 9.81:.0f} g)")
    a.legend(loc="upper left", fontsize=9)

    # 4: pins
    a = ax[3]
    a.step(t[w], D["pin_tether"][w] + 1.2, where="post", color="#8e44ad", label="tether pin (GPIO14)")
    a.step(t[w], D["pin_para"][w], where="post", color="#e67e22", label="chute pin (GPIO13)")
    a.set_yticks([]); a.set_xlabel("time since boot (s)"); a.legend(loc="center right", fontsize=9)
    a.set_title("Cutdown pins (turned off by esp_timer)")

    fig.tight_layout()
    fig.savefig(f"{d}/flight.png", dpi=110)
    print(f"wrote {d}/flight.png")


if __name__ == "__main__":
    main()
