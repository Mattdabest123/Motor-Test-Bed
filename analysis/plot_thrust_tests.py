"""Summarise and plot the 20 A, 30 A and 40 A thrust tests.

Run from the repository root:
    pip install pandas matplotlib
    python analysis/plot_thrust_tests.py

Writes data/thrust_tests/summary.csv and images/thrust_tests.png
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "data" / "thrust_tests"

# Steady part of each run, in seconds after the first sample (read off the plots)
HOLD = {20: (14.0, 30.0), 30: (10.5, 25.0), 40: (9.5, 26.0)}
COLORS = {20: "#1f6fb2", 30: "#c2571a", 40: "#2a7f4f"}

rows = []
fig, (top, bottom) = plt.subplots(2, 1, figsize=(9, 7), dpi=150, sharex=True)

for amps, (start, end) in HOLD.items():
    run = pd.read_csv(DATA / f"test_{amps}A.csv")
    t = run["time_s"] - run["time_s"].iloc[0]
    hold = run[(t >= start) & (t <= end)]
    ht = t[hold.index]

    first = hold.loc[ht < start + 2, "thrust_g"].mean()
    last = hold.loc[ht > end - 2, "thrust_g"].mean()
    current = hold["current_A"].mean()
    thrust = hold["thrust_g"].mean()
    rows.append({
        "test": f"{amps} A",
        "hold_s": end - start,
        "mean_current_A": round(current, 1),
        "mean_thrust_g": round(thrust),
        "mean_thrust_N": round(thrust * 9.80665e-3, 1),
        "peak_thrust_g": round(run["thrust_g"].max()),
        "thrust_per_amp_g": round(thrust / current, 1),
        "thrust_change_pct": round((last / first - 1) * 100, 1),
    })

    top.plot(t, run["thrust_g"], color=COLORS[amps], lw=1.8)
    top.text(ht.iloc[-1] - 5, hold["thrust_g"].iloc[-1] + 70, f"{amps} A test",
             color=COLORS[amps], ha="right", weight="bold")
    bottom.plot(t, run["current_A"], color=COLORS[amps], lw=1.1)

top.set_ylabel("Thrust (g)")
top.set_ylim(0, 2100)
top.set_title("Static thrust tests: thrust and current over time")
bottom.set_ylabel("Current (A)")
bottom.set_xlabel("Time since start of run (s)")
for ax in (top, bottom):
    ax.grid(alpha=0.25)
    ax.spines[["top", "right"]].set_visible(False)

fig.tight_layout()
fig.savefig(ROOT / "images" / "thrust_tests.png")

summary = pd.DataFrame(rows)
summary.to_csv(DATA / "summary.csv", index=False)
print(summary.to_string(index=False))
