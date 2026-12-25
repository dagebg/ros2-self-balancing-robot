"""Draws docs/img/repeat_light.svg and repeat_dark.svg: every stand-up and landing of one series.

python docs/plots/repeatability.py      needs matplotlib

repeat.csv comes from tools/series.py: tilt [deg] over the time [s] since the motors started (up) or
until they stopped (down).
"""

import csv
import itertools
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from animation import THEMES

HERE = Path(__file__).resolve().parent
PARTS = {
    "up": ("Stands up", "Time since the motors started in s", (-0.08, 1.24)),
    "down": ("Lies down", "Time until the motors stop in s", (-1.08, 0.44)),
}


def curves():
    with (HERE / "repeat.csv").open() as file:
        rows = list(csv.DictReader(file))
    result = {part: [] for part in PARTS}
    for (part, _), group in itertools.groupby(rows, key=lambda row: (row["part"], row["run"])):
        points = [(float(row["time"]), float(row["pitch"])) for row in group]
        result[part].append(np.transpose(points))
    return result


def main():
    plt.rcParams.update({"font.size": 11, "svg.fonttype": "path", "svg.hashsalt": "robot"})
    data = curves()
    for name, theme in THEMES.items():
        figure, axes = plt.subplots(1, 2, figsize=(8.6, 3.1), sharey=True, layout="constrained")
        figure.set_facecolor(theme["back"])
        for axis, (part, (title, label, limits)) in zip(axes, PARTS.items(), strict=True):
            for time, pitch in data[part]:
                axis.plot(time, pitch, color=theme["blue"], lw=1, alpha=0.3)
            middle = np.median([pitch for _, pitch in data[part]], axis=0)
            axis.plot(data[part][0][0], middle, color=theme["ink"], lw=2.2)
            text = {"transform": axis.transAxes, "ha": "right", "color": theme["ink"]}
            axis.text(0.97, 0.52, title, weight="bold", fontsize=13, **text)
            text["color"] = theme["muted"]
            axis.text(0.97, 0.43, f"{len(data[part])} of {len(data[part])} times", **text)
            axis.set_xlabel(label, color=theme["muted"])
            axis.set(xlim=limits, ylim=(-19, 31), yticks=range(-10, 31, 10))
            axis.set_facecolor(theme["back"])
            axis.tick_params(colors=theme["muted"], length=0)
            axis.grid(axis="y", color=theme["faint"], lw=1)
            axis.spines[:].set_visible(False)
        axes[0].set_ylabel("Tilt in °", color=theme["muted"])
        path = HERE.parent / "img" / f"repeat_{name}.svg"
        figure.savefig(path, facecolor=theme["back"], metadata={"Date": None})
        plt.close(figure)
        print(path.name, round(path.stat().st_size / 1e3), "kB")


if __name__ == "__main__":
    main()
