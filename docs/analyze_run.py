"""Create a reproducible telemetry chart from the supplied experimental recording."""
from pathlib import Path
import csv
import numpy as np
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
with (ROOT / "data" / "corrida_20261211_173433.csv").open() as handle:
    rows = list(csv.DictReader(handle))
def col(name):
    return np.array([float(row[name]) for row in rows])
t = col("t_s")
lost = col("lest") == 2
print(f"Samples: {len(t)}; last timestamp: {t[-1]:.2f} s; lost-line samples: {lost.sum()}")
print(f"Absolute position error: {np.mean(np.abs(col('lpos'))):.1f} mm")
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
fig, ax = plt.subplots(3, 1, figsize=(10, 7.1), sharex=True)
fig.patch.set_facecolor("#F6F9FC")
for axis in ax:
    axis.set_facecolor("white")
    axis.grid(alpha=.18)
    axis.set_xlim(t[0], t[-1])
ax[0].plot(t, col("lpos"), color="#116B8D", lw=1.1)
ax[0].axhline(0, color="#64748B", lw=.8)
ax[0].set_ylabel("Position (mm)")
ax[0].set_ylim(-48, 48)
ax[1].plot(t, col("ref_1"), color="#94A3B8", lw=1.1, label="M1 target")
ax[1].plot(t, col("rpmf_1"), color="#126B8D", lw=1.2, label="M1 measured")
ax[1].plot(t, col("ref_2"), color="#F1A97E", lw=1.1, label="M2 target")
ax[1].plot(t, col("rpmf_2"), color="#BE5A22", lw=1.1, label="M2 measured")
ax[1].legend(loc="upper right", fontsize=8, ncol=2)
ax[1].set_ylabel("Speed (RPM)")
ax[2].plot(t, col("u_1"), color="#126B8D", lw=1.0, label="Motor 1")
ax[2].plot(t, col("u_2"), color="#BE5A22", lw=1.0, label="Motor 2")
ax[2].legend(loc="upper right", fontsize=8)
ax[2].set_ylabel("PWM counts")
ax[2].set_xlabel("Recorded time (s)")
fig.suptitle("Winnie-Pooh | Experimental telemetry", fontsize=19, fontweight="bold", x=.08, ha="left", color="#142C43", y=.98)
fig.text(.08,.925, "11 Dec 2026  •  783 samples  •  30 ms log interval  •  0 lost-line samples", color="#475569")
fig.tight_layout(rect=[.05,.02,.98,.90], h_pad=1.1)
fig.savefig(ROOT / "assets" / "telemetry.png", dpi=160, bbox_inches="tight")
