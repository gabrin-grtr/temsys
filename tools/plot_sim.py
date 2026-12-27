#!/usr/bin/env python3
"""Optional CSV trace plotter for sim_csv_write_* outputs."""

import csv
import sys


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: plot_sim.py <trace.csv> [output.png]")
        return 1

    import matplotlib.pyplot as plt

    t, ref, y_clean, y_meas, u = [], [], [], [], []
    with open(sys.argv[1], newline="") as fp:
        for row in csv.DictReader(fp):
            t.append(float(row["t_s"]))
            ref.append(float(row["ref"]))
            y_clean.append(float(row["y_clean"]))
            y_meas.append(float(row["y_meas"]))
            u.append(float(row["u"]))

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
    ax1.plot(t, y_meas, alpha=0.4, label="Measured (y_meas)")
    ax1.plot(t, y_clean, linewidth=1.8, label="Plant (y_clean)")
    ax1.plot(t, ref, "--", linewidth=1.2, label="Reference")
    ax1.set_ylabel("Output")
    ax1.legend()
    ax1.grid(True, alpha=0.3)

    ax2.plot(t, u, linewidth=1.5, label="Control (u)")
    ax2.set_xlabel("Time [s]")
    ax2.set_ylabel("Actuator")
    ax2.legend()
    ax2.grid(True, alpha=0.3)

    fig.tight_layout()
    if len(sys.argv) >= 3:
        fig.savefig(sys.argv[2], dpi=150)
    else:
        plt.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
