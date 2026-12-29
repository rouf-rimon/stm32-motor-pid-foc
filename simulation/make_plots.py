#!/usr/bin/env python3
"""Generate result plots + CSV into ../data/ (simulated data, labelled)."""
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from foc_sim import foc_metrics, simulate_foc
from motor_sim import (MANUAL_GAINS, grid_search_autotune, pole_placement_gains,
                       simulate_dc, step_metrics)

DATA = os.path.join(os.path.dirname(__file__), "..", "data")
os.makedirs(DATA, exist_ok=True)


def main() -> None:
    auto, _ = grid_search_autotune()
    pp = pole_placement_gains()
    runs = [("Manual", MANUAL_GAINS), ("Pole placement", pp),
            ("Grid-search auto-tune", auto)]

    fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    rows = []
    for label, gains in runs:
        res = simulate_dc(gains)
        m = step_metrics(res)
        rows.append({"controller": label, "kp": gains.kp, "ki": gains.ki,
                     "kd": gains.kd, **m})
        axes[0].plot(res["t"], res["rpm"], label=label)
        axes[1].plot(res["t"], res["current"], label=label)
    axes[0].axhline(1500, ls="--", c="grey", lw=1)
    axes[0].axvline(2.5, ls=":", c="grey", lw=1)
    axes[0].annotate("+0.07 N m load step", (2.53, 900))
    axes[0].set_ylabel("Speed [rpm]")
    axes[0].set_title("DC motor cascade control — SIMULATED\n"
                      "0→1500 rpm step, current limit 4 A, encoder 2048 CPR")
    axes[0].legend(); axes[0].grid(alpha=0.3)
    axes[1].axhline(4.0, ls="--", c="red", lw=1, label="I limit")
    axes[1].set_ylabel("Armature current [A]"); axes[1].set_xlabel("Time [s]")
    axes[1].legend(); axes[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(DATA, "dc_step_response.png"), dpi=150)
    plt.close(fig)

    foc = simulate_foc()
    foc_off = simulate_foc(angle_offset_deg=15.0)
    fm = foc_metrics(foc)
    rows.append({"controller": "FOC (BLDC, id=0)", "kp": "", "ki": "",
                 "kd": "", **fm})
    fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    axes[0].plot(foc["t"], foc["rpm"], label="FOC speed")
    axes[0].axhline(2000, ls="--", c="grey", lw=1)
    axes[0].axvline(1.0, ls=":", c="grey", lw=1)
    axes[0].annotate("+0.15 N m load step", (1.02, 1200))
    axes[0].set_ylabel("Speed [rpm]")
    axes[0].set_title("BLDC FOC (id_ref = 0) — SIMULATED\n"
                      "0→2000 rpm, iq limit 6 A")
    axes[0].legend(); axes[0].grid(alpha=0.3)
    axes[1].plot(foc["t"], foc["iq"], label="iq (torque current)")
    axes[1].plot(foc["t"], foc["id"], label="id (aligned)")
    axes[1].plot(foc_off["t"], foc_off["id"],
                 label="id (15° elec. encoder offset)")
    axes[1].set_ylabel("Current [A]"); axes[1].set_xlabel("Time [s]")
    axes[1].legend(); axes[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(DATA, "foc_response.png"), dpi=150)
    plt.close(fig)

    keys = sorted({k for r in rows for k in r})
    with open(os.path.join(DATA, "results_summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader(); w.writerows(rows)
    print("Wrote data/dc_step_response.png, data/foc_response.png, "
          "data/results_summary.csv")
    for r in rows:
        print(r["controller"], {k: (round(v, 3) if isinstance(v, float) else v)
                                 for k, v in r.items() if k != "controller"})


if __name__ == "__main__":
    main()
