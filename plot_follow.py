"""Plot and summarise follow_log.csv from leader_follower.

Usage:  python plot_follow.py [follow_log.csv]
Writes <log name>.png next to the log and prints key numbers.
"""
import csv
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")  # no display needed (WSL)
import matplotlib.pyplot as plt

path = Path(sys.argv[1] if len(sys.argv) > 1 else "follow_log.csv")

t, err_h, err_d, speed = [], [], [], []
with path.open() as f:
    for row in csv.DictReader(f):
        en, ee, ed = float(row["err_n"]), float(row["err_e"]), float(row["err_d"])
        if math.isnan(en):
            continue  # leader-lost samples
        t.append(float(row["t"]))
        err_h.append(math.hypot(en, ee))
        err_d.append(ed)
        speed.append(math.hypot(float(row["vn"]), float(row["ve"])))

if not t:
    sys.exit("No valid samples in log")

n = len(err_h)
rms = math.sqrt(sum(e * e for e in err_h) / n)
under_1m = sum(e < 1.0 for e in err_h) / n * 100
print(f"Samples:                 {n} ({t[-1] - t[0]:.1f} s)")
print(f"Horizontal error mean:   {sum(err_h) / n:.2f} m")
print(f"Horizontal error RMS:    {rms:.2f} m")
print(f"Horizontal error max:    {max(err_h):.2f} m at t={t[err_h.index(max(err_h))]:.1f} s")
print(f"Time within 1 m of slot: {under_1m:.0f} %")
print(f"Vertical error max:      {max(abs(e) for e in err_d):.2f} m")

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
ax1.plot(t, err_h, label="horizontal error")
ax1.plot(t, [abs(e) for e in err_d], label="vertical error", alpha=0.7)
ax1.axhline(1.0, color="grey", linestyle="--", linewidth=0.8)
ax1.set_ylabel("error from slot (m)")
ax1.legend()
ax1.set_title(f"{path.stem}: RMS {rms:.2f} m, max {max(err_h):.2f} m, {under_1m:.0f}% within 1 m")

ax2.plot(t, speed, color="tab:green")
ax2.set_ylabel("follower cmd speed (m/s)")
ax2.set_xlabel("time (s)")

fig.tight_layout()
out = path.with_suffix(".png")
fig.savefig(out, dpi=120)
print(f"Plot saved to {out}")