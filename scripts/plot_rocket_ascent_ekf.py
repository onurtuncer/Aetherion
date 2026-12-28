#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Aetherion
# Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""Figure of doc/examples/rocket_ascent_ekf.rst from the CSVs that RocketAscentEkf writes.

Usage:
  RocketAscentEkf --seeds 100 --output ascent
  python scripts/plot_rocket_ascent_ekf.py ascent doc/_static/sensor_fusion/rocket_ascent_ekf.png
"""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import pandas as pd  # noqa: E402

FT = 0.3048
NASA = Path(__file__).resolve().parent.parent / "data/Atmos_17_TwoStageRocketToOrbit/Atmos_17_sim_04.csv"
BURNS = ((0.0, 37.4), (131.8, 193.0))
BLUE, ORANGE, GREY = "#1f5fa8", "#c8591a", "#6B6B6B"


def means(series_csv):
    s = pd.read_csv(series_csv)
    s = s[s.reset == "full"]
    key = ["scalar", "convention", "t_s"]
    out = s.groupby(key)[["nees", "sigma_tilt_deg"]].mean()
    out["tilt_rms"] = (s.tilt_deg**2).groupby([s[k] for k in key]).mean() ** 0.5
    return out, s.seed.nunique()


def chi2_band(dof):
    """95 % interval of chi^2 with a large number of degrees of freedom, over dof (Wilson-Hilferty)."""
    c = 2.0 / (9.0 * dof)
    return tuple((1.0 - c + z * c**0.5) ** 3 for z in (-1.959964, 1.959964))


def main():
    prefix, target = sys.argv[1], sys.argv[2]
    g, seeds = means(prefix + "_series.csv")
    truth = pd.read_csv(prefix + "_truth.csv")
    nasa = pd.read_csv(NASA, index_col=False)
    plt.rcParams.update({"font.size": 9, "xtick.labelsize": 8, "ytick.labelsize": 8, "legend.fontsize": 8,
                         "legend.frameon": False, "axes.spines.top": False, "axes.spines.right": False})
    fig, ax = plt.subplots(3, 1, figsize=(8.0, 7.2), sharex=True, gridspec_kw={"height_ratios": [1, 1.35, 1.35], "hspace": 0.12})
    for a in ax:
        for lo, hi in BURNS:
            a.axvspan(lo, hi, color="#efefef", lw=0, zorder=0)

    ax[0].plot(truth.t_s, truth.altitude_m / 1e3, color="k", lw=1.5, label="Aetherion (truth of this study)")
    ax[0].plot(nasa["time"], nasa["altitudeMsl_ft"] * FT / 1e3, color=GREY, lw=1.2, ls=(0, (4, 3)), label="NASA simulation 04")
    ax[0].set(ylabel="Altitude (km)", ylim=(-8, 300))
    ax[0].legend(loc="upper left", bbox_to_anchor=(0.0, 0.88))
    for x, name in ((18.7, "Stage 1"), (84.6, "Coast"), (162.4, "Stage 2")):
        ax[0].text(x, 280, name, ha="center", va="center", fontsize=8, color=GREY)

    lo, hi = chi2_band(16 * seeds)
    ax[1].axhspan(16 * lo, 16 * hi, color="#cfe3cf", lw=0, zorder=1)
    for scalar, conv, color, ls, lw, label in (
            ("double", "LI", "k", "-", 1.8, "Both conventions, double"),
            ("mixed", "LI", BLUE, (0, (2, 2)), 1.8, "Left-invariant, float32 covariance"),
            ("mixed", "RI", ORANGE, "-", 1.5, "Right-invariant, float32 covariance"),
            ("float", "LI", GREY, (0, (5, 2, 1, 2)), 1.3, "Left-invariant, float32 state and covariance")):
        ax[1].plot(g.loc[scalar, conv].nees, color=color, ls=ls, lw=lw, label=label)
    ax[1].set_yscale("log")
    ax[1].set(ylabel="Mean NEES, 16 states", ylim=(8, 6e4))
    ax[1].set_yticks([10, 100, 1000, 10000], ["10", "100", "1k", "10k"])
    ax[1].legend(loc="upper left")

    d, m = g.loc["double", "LI"], g.loc["mixed", "RI"]
    ax[2].plot(d.tilt_rms, color="k", lw=1.8, label="Actual error, double")
    ax[2].plot(d.sigma_tilt_deg, color=BLUE, lw=1.8, ls=(0, (2, 2)), label="Reported, double")
    ax[2].plot(m.tilt_rms, color=ORANGE, lw=1.5, label="Actual error, right-invariant float32 covariance")
    ax[2].plot(m.sigma_tilt_deg, color=ORANGE, lw=1.5, ls=(0, (2, 2)), label="Reported, right-invariant float32 covariance")
    ax[2].set(ylabel="Tilt, RMS (deg)", xlabel="Time (s)", xlim=(0, 200), ylim=(0, 9))
    ax[2].legend(loc="upper left")
    for a, letter in zip(ax, "abc"):
        a.text(-0.09, 0.98, letter, transform=a.transAxes, fontsize=10, fontweight="bold")
    fig.align_ylabels(ax)
    fig.savefig(target, dpi=200, bbox_inches="tight")


if __name__ == "__main__":
    main()
