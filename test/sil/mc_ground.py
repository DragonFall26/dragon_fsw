"""Monte Carlo of V2's ground reference error: vehicle on the ground, many GPS noise seeds.
usage: python3 mc_ground.py [N]   (run from test/sil/, after make)"""

import os
import re
import subprocess
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

N = int(sys.argv[1]) if len(sys.argv) > 1 else 200
TAUS = [20, 60, 300]   # s, how slowly the gps error wanders. 60 is the harness default (a guess)
OUT = "out/mc_ground"


def ground_ref(tau, seed):
    d = f"{OUT}/tau{tau}_s{seed}"
    subprocess.run(["./build/sil", "--alt", "0", "--release", "100000", "--tmax", "190",
                    "--gps-tau", str(tau), "--seed", str(seed), "--out", d],
                   check=True, stdout=subprocess.DEVNULL)
    m = re.search(r"ground ref (-?[\d.]+) m MSL", open(f"{d}/serial.log").read())
    return float(m.group(1)) if m else np.nan   # truth is 0 m MSL


def main():
    os.makedirs(OUT, exist_ok=True)
    res = {tau: np.array([ground_ref(tau, s) for s in range(1, N + 1)]) for tau in TAUS}

    fig, ax = plt.subplots(figsize=(9, 4.5))
    bins = np.linspace(-3, 3, 49)
    colors = {20: "#2e8b57", 60: "#1f6fb2", 300: "#c0392b"}
    lines = []
    for tau in TAUS:
        e = res[tau]
        ok = e[np.isfinite(e)]
        ax.hist(ok, bins=bins, histtype="step", lw=2, color=colors[tau],
                label=f"wander time {tau} s: sigma {ok.std():.2f} m, worst {np.abs(ok).max():.2f} m")
        lines.append(f"tau {tau:>3} s: n={len(ok)}/{N}, mean {ok.mean():+.2f} m, sigma {ok.std():.2f} m, "
                     f"95% within +-{np.percentile(np.abs(ok), 95):.2f} m, worst {np.abs(ok).max():.2f} m")
    ax.axvline(0, color="k", lw=1)
    ax.set_xlabel("V2 ground reference error (m)   [truth = 0]")
    ax.set_ylabel(f"runs (of {N} per case)")
    ax.set_title("V2 ground reference error, GPS altitude sigma 0.84 m (measured)\n"
                 "How slowly the error wanders is not measured: three guesses")
    ax.legend(fontsize=9)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(f"{OUT}/mc_ground.png", dpi=120)
    print("\n".join(lines))
    print(f"wrote {OUT}/mc_ground.png")


if __name__ == "__main__":
    main()
