"""Plot CTE from the standard AV delay sweep CSV. Requires matplotlib."""

import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

FIGURES = Path(__file__).resolve().parent
with (FIGURES.parent / "results" / "delay_sweep.csv").open(encoding="utf-8", newline="") as source:
    rows = list(csv.DictReader(source))

speeds = sorted({float(row["v_set"]) for row in rows})
styles = [
    ("pure_pursuit", False, "Pure pursuit", "#0072B2", "o"),
    ("stanley", False, "Stanley", "#D55E00", "s"),
    ("mpc", False, "MPC", "#009E73", "^"),
    ("mpc", True, "MPC bù trễ", "#A44896", "D"),
]
fig, panels = plt.subplots(1, len(speeds), figsize=(10, 3.7), sharey=True, layout="constrained")
for axis, speed in zip(panels, speeds):
    for kind, compensated, title, color, marker in styles:
        points = [
            row for row in rows
            if row["kind"] == kind and float(row["v_set"]) == speed
            and (bool(float(row["comp_delay"] or 0)) == compensated
                 or (kind == "mpc" and not float(row["delay"])))
        ]
        points.sort(key=lambda row: float(row["delay"]))
        if not points:
            continue
        delays = [float(point["delay"]) for point in points]
        errors = [float(point["cte_rms"]) for point in points]
        axis.plot(delays, errors, color=color, label=title, linestyle="--" if compensated else "-")
        for delay, error, point in zip(delays, errors, points):
            face = color if point["completed"] == "1" else "white"
            axis.scatter(delay, error, marker=marker, edgecolors=color, facecolors=face, zorder=3)
    axis.set_title(f"Tốc độ đặt {speed:g} m/s")
    axis.set_xlabel("Trễ actuator (s)")
    axis.set_xticks([0, 0.1, 0.2, 0.3])
    axis.grid(alpha=0.25)
panels[0].set_ylabel("CTE rms (m)")
fig.suptitle("Sai số bám làn trên đường trống khi lệnh lái tới trễ")
handles, labels = panels[0].get_legend_handles_labels()
fig.legend(handles, labels, loc="outside lower center", ncol=4, frameon=False,
           title="Điểm rỗng biểu thị lượt không hoàn thành")
fig.savefig(FIGURES / "cte-theo-tre.png", dpi=160)
