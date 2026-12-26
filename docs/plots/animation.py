"""Draws docs/img/run_light.gif and run_dark.gif: one recorded run of the robot, to scale.

python docs/plots/animation.py      needs matplotlib and pillow

run.csv holds four parts of one run from tools/series.py: time [s], pitch [deg], mean motor command
[share of full] and distance on the floor [m].
"""

import csv
import io
import itertools
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, FancyBboxPatch
from matplotlib.transforms import Affine2D
from PIL import Image

HERE = Path(__file__).resolve().parent
FPS = 20
CM = 100.0
RADIUS = 4.0  # [cm] of the wheels
THEMES = {
    "light": {
        "back": "#ffffff",
        "ink": "#1f2328",
        "muted": "#8c959f",
        "faint": "#e4e8ec",
        "blue": "#0969da",
        "body": "#f2f4f6",
        "wheel": "#b6bec7",
    },
    "dark": {
        "back": "#0d1117",
        "ink": "#e6edf3",
        "muted": "#7d8590",
        "faint": "#21262d",
        "blue": "#4493f8",
        "body": "#30363d",
        "wheel": "#6e7681",
    },
}


def phases():
    with (HERE / "run.csv").open() as file:
        rows = list(csv.DictReader(file))
    for name, group in itertools.groupby(rows, key=lambda row: row["phase"]):
        group = list(group)
        columns = ("time", "pitch", "motor", "way")
        yield (
            name,
            float(group[0]["speed"]),
            {key: np.array([float(row[key]) for row in group]) for key in columns},
        )


def draw_robot(axis, x, pitch, wheel_angle, theme):
    """Side view in cm, forward is to the right."""
    turn = Affine2D().rotate_deg(-pitch).translate(x, RADIUS) + axis.transData
    for post in (-4.4, 4.4):
        axis.plot([post, post], [-1, 7.7], color=theme["muted"], lw=3, transform=turn, zorder=2)
    battery = FancyBboxPatch(
        (-4.8, 8.1), 9.6, 2.7, boxstyle="round,pad=0,rounding_size=0.5", transform=turn, zorder=3
    )
    battery.set(facecolor=theme["body"], edgecolor=theme["ink"], linewidth=1.5)
    axis.add_patch(battery)
    for deck in (-1.2, 3.1, 7.7):
        style = {"color": theme["ink"], "lw": 4.5, "solid_capstyle": "round", "zorder": 3}
        axis.plot([-5.6, 5.6], [deck, deck], transform=turn, **style)
    axis.add_patch(Circle((5.6, 4.4), 0.75, fc="white", ec="#1f2328", transform=turn, zorder=4))
    axis.add_patch(Circle((5.9, 4.4), 0.35, fc="#1f2328", transform=turn, zorder=5))
    tyre = Circle((x, RADIUS), RADIUS, fc=theme["wheel"], ec=theme["ink"], lw=1.5, zorder=6)
    axis.add_patch(tyre)
    for spoke in np.radians([0, 60, 120]) - wheel_angle:
        dx, dy = 3.0 * np.cos(spoke), 3.0 * np.sin(spoke)
        line = ([x - dx, x + dx], [RADIUS - dy, RADIUS + dy])
        axis.plot(*line, color=theme["back"], lw=1.6, zorder=7)
    axis.add_patch(Circle((x, RADIUS), 1.0, fc=theme["ink"], zorder=8))


def draw_floor(axis, camera, theme):
    left, right = axis.get_xlim()
    axis.plot([left, right], [0, 0], color=theme["ink"], lw=1.5)
    for mark in range(int(left // 5) * 5, int(right) + 5, 5):
        length = 1.0 if mark % 10 == 0 else 0.6
        axis.plot([mark, mark], [0, -length], color=theme["muted"], lw=1, clip_on=True)
        if mark % 10 == 0 and left + 1.5 < mark < right - 1.5:
            text = f"{mark} cm" if mark else "start"
            axis.text(mark, -1.5, text, ha="center", va="top", fontsize=9, color=theme["muted"])


def frames(theme):
    parts = list(phases())
    starts = np.cumsum([0] + [part[2]["time"][-1] / part[1] for part in parts])  # [s] of the film
    figure = plt.figure(figsize=(8.6, 4.5), dpi=100, facecolor=theme["back"])
    stage = figure.add_axes([0.0, 0.45, 1.0, 0.55])
    chart = figure.add_axes([0.085, 0.04, 0.885, 0.27], facecolor=theme["back"])
    camera = 0.0
    for number, (_, speed, data) in enumerate(parts):
        count = int(data["time"][-1] / speed * FPS)
        for i in range(count + 1):
            now = min(data["time"][-1], i / FPS * speed)
            pitch, motor, way = (np.interp(now, data["time"], data[k]) for k in list(data)[1:])
            x = way * CM
            target = x + 4
            camera = target if i == 0 else camera + 0.12 * (target - camera)

            stage.clear()
            stage.axis("off")
            stage.set(xlim=(camera - 37.6, camera + 37.6), ylim=(-4.2, 17.4))
            stage.set_aspect("equal", adjustable="box")
            draw_floor(stage, camera, theme)
            draw_robot(stage, x, pitch, way * CM / RADIUS - np.radians(pitch), theme)
            if abs(motor) > 0.04:
                arrow = {"arrowstyle": "-|>", "color": theme["blue"], "lw": 3, "mutation_scale": 18}
                arrow.update(shrinkA=0, shrinkB=0)
                tip = x + np.sign(motor) * (6.5 + 9 * abs(motor))
                stage.annotate("", (tip, 1.6), (x + np.sign(motor) * 6.5, 1.6), arrowprops=arrow)

            chart.clear()
            chart.set(xlim=(0, starts[-1]), ylim=(-17, 31), yticks=(-10, 0, 10, 20, 30), xticks=[])
            chart.tick_params(colors=theme["muted"], labelsize=10, length=0)
            chart.set_ylabel("Tilt in °", color=theme["muted"], fontsize=11)
            for side in chart.spines.values():
                side.set_visible(False)
            chart.grid(axis="y", color=theme["faint"], lw=1)
            chart.set_axisbelow(True)
            for k, (_, other_speed, other) in enumerate(parts[: number + 1]):
                shown = other["time"] <= (now if k == number else np.inf)
                time = starts[k] + other["time"][shown] / other_speed
                colour = theme["blue"] if k == number else theme["muted"]
                chart.plot(time, other["pitch"][shown], color=colour, lw=2.4)
            for k, (label, other_speed, _) in enumerate(parts):
                middle = (starts[k] + starts[k + 1]) / 2
                style = {"ha": "center", "color": theme["ink" if k == number else "muted"]}
                weight = "bold" if k == number else "normal"
                chart.text(middle, 39, label, fontsize=13, weight=weight, **style)
                note = "half speed" if other_speed < 1 else "real time"
                chart.text(middle, 33.5, note, fontsize=9, ha="center", color=theme["muted"])
            for start in starts[1:-1]:
                chart.axvline(start, color=theme["muted"], lw=1, ls=(0, (2, 3)))
            chart.plot(starts[number] + now / speed, pitch, "o", color=theme["blue"], ms=8)

            buffer = io.BytesIO()
            figure.savefig(buffer, facecolor=theme["back"])
            yield Image.open(buffer).convert("RGB")
    plt.close(figure)


def main():
    for name, theme in THEMES.items():
        images = list(frames(theme))
        palette = images[len(images) // 3].quantize(64, dither=Image.Dither.NONE)
        images = [image.quantize(palette=palette, dither=Image.Dither.NONE) for image in images]
        back = images[0].getpixel((0, 0))  # the quantisation shifts the background a little
        for image in images:
            colours = image.getpalette()
            colours[3 * back : 3 * back + 3] = bytes.fromhex(theme["back"][1:])
            image.putpalette(colours)
        durations = [1000 // FPS] * len(images)
        durations[-1] = 1800  # before it starts again
        path = HERE.parent / "img" / f"run_{name}.gif"
        images[0].save(
            path, save_all=True, append_images=images[1:], duration=durations, loop=0, optimize=True
        )
        print(path.name, len(images), "frames,", round(path.stat().st_size / 1e6, 1), "MB")


if __name__ == "__main__":
    main()
