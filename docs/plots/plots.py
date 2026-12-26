"""Draws the two plots of the README in docs/img, each for the light and the dark theme.

python docs/plots/plots.py      needs matplotlib

The data come from one series of 50 runs with tools/series.py.
repeat.csv: tilt [deg] over the time [s] since the motors started (up) or until they stopped (down).
commands.csv: tilt rate [deg/s] while the robot gets four short commands, with the full lean at once
(before) and with a smoothed one (now).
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
PLOTS = {
    "repeat": {
        "label": "Tilt in °",
        "y": (-19, 31, range(-10, 31, 10)),
        "up": ("Stands up", "{n} of 50 times", "Time since the motors started in s", (-0.08, 1.24)),
        "down": ("Lies down", "{n} of 50 times", "Time until the motors stop in s", (-1.08, 0.44)),
    },
    "commands": {
        "label": "Tilt rate in °/s",
        "y": (-290, 350, range(-200, 201, 100)),
        "before": (
            "Full lean at once",
            "{n} runs",
            "Time in s, four short commands",
            (-0.15, 2.95),
        ),
        "now": ("Smoothed lean", "{n} runs", "Time in s, four short commands", (-0.15, 2.95)),
    },
}


def curves(name):
    with (HERE / f"{name}.csv").open() as file:
        rows = list(csv.reader(file))[1:]
    result = {}
    for (part, _), group in itertools.groupby(rows, key=lambda row: (row[0], row[1])):
        points = [(float(row[2]), float(row[3])) for row in group]
        result.setdefault(part, []).append(np.transpose(points))
    return result


def draw(name, plot, theme):
    figure, axes = plt.subplots(1, 2, figsize=(8.6, 3.1), sharey=True, layout="constrained")
    figure.set_facecolor(theme["back"])
    for axis, (part, runs) in zip(axes, curves(name).items(), strict=True):
        title, note, label, limits = plot[part]
        for time, values in runs:
            axis.plot(
                time, values, color=theme["blue"], lw=1, alpha=0.3 if name == "repeat" else 0.5
            )
        if name == "repeat":
            middle = np.median([values for _, values in runs], axis=0)
            axis.plot(runs[0][0], middle, color=theme["ink"], lw=2.2)
        height = 0.52 if name == "repeat" else 0.91
        text = {"transform": axis.transAxes, "ha": "right", "x": 0.97}
        axis.text(y=height, s=title, weight="bold", fontsize=13, color=theme["ink"], **text)
        axis.text(y=height - 0.09, s=note.format(n=len(runs)), color=theme["muted"], **text)
        axis.set_xlabel(label, color=theme["muted"])
        low, high, ticks = plot["y"]
        axis.set(xlim=limits, ylim=(low, high), yticks=ticks, facecolor=theme["back"])
        axis.tick_params(colors=theme["muted"], length=0)
        axis.grid(axis="y", color=theme["faint"], lw=1)
        axis.spines[:].set_visible(False)
    axes[0].set_ylabel(plot["label"], color=theme["muted"])
    return figure


def main():
    plt.rcParams.update({"font.size": 11, "path.simplify_threshold": 0.4})
    for name, plot in PLOTS.items():
        for theme_name, theme in THEMES.items():
            figure = draw(name, plot, theme)
            path = HERE.parent / "img" / f"{name}_{theme_name}.webp"
            figure.savefig(path, dpi=220, facecolor=theme["back"], pil_kwargs={"quality": 90})
            plt.close(figure)
            print(path.name, round(path.stat().st_size / 1e3), "kB")


if __name__ == "__main__":
    main()
