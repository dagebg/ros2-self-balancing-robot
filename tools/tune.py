#!/usr/bin/python3
"""Measures how well the robot balances and drives, and tunes the controller by itself.

tools/tune.py           starts, or continues the last unfinished session
tools/tune.py --new     starts from the beginning
tools/tune.py --measure only measures the current values
tools/tune.py --duel pitch_kd=0.09 vel_kp=0.24     compares these values with the current ones

Every trial stands, gets pushes from the motors, drives, reacts to short key presses, turns and
drives a curve. A plan of 24 trials changes all parameters at the same time (Plackett-Burman design
with foldover), so that every trial says something about every parameter. The values it recommends
then have to win a direct comparison with the current ones. All data is on disk at once
(logs/tune/...): the raw recording, one line per trial and the state to continue from. Enter
switches the robot off.
"""

import argparse
import datetime
import json
import math
import os
import random
import re
import struct
import time
from pathlib import Path

from robot import Keyboard, Robot, Voice, lies_still

FOLDER = Path(os.environ.get("TUNE_DIR", Path(__file__).resolve().parents[1] / "logs" / "tune"))
TICK = 0.005  # [s]
METRES_PER_COUNT = 2 * math.pi * 0.040 / 4284
FIELDS = ("pitch", "rate", "yaw", "left", "right", "left_ticks", "right_ticks", "speed", "turn")
SCALES = (0.01, 0.1, 0.1, 0.001, 0.001, 1, 1, 0.001, 0.001)

START = {"pitch_kp": 4.0, "pitch_ki": 26.0, "pitch_kd": 0.05, "vel_kp": 0.3, "vel_ki": 0.1}
START.update({"yaw_kp": 0.12, "yaw_ki": 0.4, "friction": 0.04})
START.update({"max_vel": 0.3, "max_acc": 0.7, "max_lean": math.radians(10), "yaw_acc": 6.0})
START.update({"lean_ff": 0.7, "lean_smooth": 0.3, "vel_lag": 0.4})
START.update({"brake_acc": 0.9, "brake_ff": 0.85, "brake_lag": 0.3})
STAND = {"stand_ki": 14.0, "stand_fric": 0.02}  # instead of pitch_ki and friction, standing still
START.update(STAND)
# The two values of each parameter in the plan, around the current ones.
FACTORS = {
    "pitch_kp": (3.3, 4.6),
    "pitch_ki": (18.0, 28.0),
    "pitch_kd": (0.04, 0.08),
    "vel_kp": (0.22, 0.32),
    "vel_ki": (0.07, 0.14),
    "yaw_kp": (0.11, 0.18),
    "yaw_ki": (0.4, 0.7),
    "friction": (0.0, 0.04),
    "lean_ff": (0.4, 1.0),
    "lean_smooth": (0.15, 0.45),
    "max_acc": (0.5, 0.9),
}
BROKEN = 1.6  # a score this bad with the current values means that something came loose
# Metric: (weight, smallest value that still counts as a difference)
METRICS = {
    "stand_shake": (2, 2.0),  # [deg/s] rms of the pitch rate
    "stand_restless": (0, 0.02),  # share of the time in which it trembles, for information
    "stand_drift": (1, 0.03),  # [m]
    "push_peak": (1, 2.0),  # [deg]
    "push_settle": (1, 0.4),  # [s]
    "drive_error": (2, 0.05),  # mean speed error / speed
    "drive_shake": (2, 4.0),  # [deg/s] rms of the fast part of the pitch rate
    "speed_over": (0, 0.1),  # highest speed above the command, as a share of it
    "speed_low": (0, 0.1),  # the lowest speed after that, as a share of the command
    "speed_time": (0, 0.3),  # [s] until 90 % of the command
    "tap_shake": (3, 4.0),  # the same during short key presses
    "turn_error": (1, 0.05),
    "turn_shake": (1, 2.0),
    "curve_error": (1, 0.05),
    "curve_shake": (1, 4.0),
}
YAW_KICK = (
    90.0  # [deg/s] in 0.1 s without a turn command. Clean trials stay below 52, bumps above 130.
)
SAFE_TILT, SAFE_SHAKE = 16.0, 130.0  # [deg], [deg/s] rms: go back to the good values at once


class Stopped(Exception):
    """Enter was pressed."""


class Fallen(Exception):
    """The robot is not balancing any more."""


class Bumped(Exception):
    """The robot got stuck or hit something: the trial says nothing about the parameters."""


def rms(values):
    values = list(values)
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else 0.0


def decode(line):
    """Yields (number, tick) for each control tick in a REC line of the firmware."""
    match = re.search(r"REC (\d+) ([0-9a-f]+)$", line)
    if not match:
        return
    data = bytes.fromhex(match[2])
    for i in range(len(data) // 18):
        raw = struct.unpack_from(">9h", data, 18 * i)
        yield int(match[1]) + i, dict(zip(FIELDS, (r * s for r, s in zip(raw, SCALES))))


def speeds(ticks, window=8):
    """Speed over ground [m/s] for every tick, from the encoders and the pitch rate."""
    result = []
    for i, tick in enumerate(ticks):
        old = ticks[max(0, i - window)]
        counts = sum(
            (tick[side] - old[side] + 32768) % 65536 - 32768
            for side in ("left_ticks", "right_ticks")
        )
        span = max(1, min(i, window)) * TICK
        result.append(METRES_PER_COUNT * counts / 2 / span + 0.040 * math.radians(tick["rate"]))
    return result


def bumped(ticks):
    """True if something turned the robot although the turn command had not changed for 0.3 s."""
    return any(
        ticks[i]["turn"] == ticks[i - 30]["turn"] == ticks[i - 60]["turn"]
        and abs(ticks[i]["yaw"] - ticks[i - 20]["yaw"]) > YAW_KICK
        for i in range(60, len(ticks))
    )


def fast_part(values, window=50):
    """Removes slow movements: subtracts the average over 0.25 s."""
    total, result = sum(values[:window]), []
    for i, value in enumerate(values):
        if window <= i:
            total += value - values[i - window]
        result.append(value - total / min(max(i + 1, window), len(values)))
    return result


def restless(values, window=60, limit=15.0):
    """Share of the time in which the rms over 0.3 s is above the limit."""
    squares = [v * v for v in values]
    total, count = sum(squares[:window]), 0
    for i in range(window, len(squares)):
        count += total > window * limit**2
        total += squares[i] - squares[i - window]
    return count / max(1, len(squares) - window)


def ramp(targets, rate):
    value, result = 0.0, []
    for target in targets:
        value += max(-rate * TICK, min(rate * TICK, target - value))
        result.append(value)
    return result


def evaluate(parts, parameters):
    """The metrics of one trial. `parts` maps the name of a part to its ticks."""
    result = {}
    if "stand" in parts:
        ticks, speed = parts["stand"], speeds(parts["stand"])
        result["stand_shake"] = rms(t["rate"] for t in ticks)
        result["stand_restless"] = restless([t["rate"] for t in ticks])
        result["stand_drift"] = abs(sum(speed) * TICK)
    pushes = [parts[name] for name in ("push+", "push-") if name in parts]
    if pushes:
        result["push_peak"] = max(abs(t["pitch"]) for ticks in pushes for t in ticks)
        settle = []
        for ticks in pushes:
            moving = [
                i
                for i, (t, v) in enumerate(zip(ticks, speeds(ticks)))
                if abs(t["pitch"]) > 1.5 or abs(v) > 0.06
            ]
            settle.append(moving[-1] * TICK if moving else 0.0)
        result["push_settle"] = sum(settle) / len(settle)
    if "drive" in parts:
        ticks = parts["drive"]
        wanted = ramp([t["speed"] for t in ticks], parameters["max_acc"])
        error = [abs(w - v) for w, v in zip(wanted, speeds(ticks))]
        result["drive_error"] = sum(error) / len(error) / max(0.05, max(map(abs, wanted)))
        result["drive_shake"] = rms(fast_part([t["rate"] for t in ticks]))
    if "long" in parts:
        drives = [
            [
                sign * v
                for t, v in zip(parts["long"], speeds(parts["long"]))
                if sign * t["speed"] > 0
            ]
            for sign in (1, -1)
        ]
        speed, peaks = parameters["max_vel"], [drive.index(max(drive)) for drive in drives]
        result["speed_over"] = mean([max(drive) / speed - 1 for drive in drives])
        result["speed_low"] = mean([min(d[peak:]) / speed for d, peak in zip(drives, peaks)])
        result["speed_time"] = TICK * mean(
            [sum(v < 0.9 * speed for v in d[: peak + 1]) for d, peak in zip(drives, peaks)]
        )
    if "tap" in parts:
        result["tap_shake"] = rms(fast_part([t["rate"] for t in parts["tap"]]))
    if "curve" in parts:
        ticks = parts["curve"]
        wanted = ramp([t["speed"] for t in ticks], parameters["max_acc"])
        error = mean([abs(w - v) for w, v in zip(wanted, speeds(ticks))])
        turning = ramp([t["turn"] for t in ticks], parameters["yaw_acc"])
        turn_error = mean([abs(w - math.radians(t["yaw"])) for w, t in zip(turning, ticks)])
        result["curve_error"] = error / 0.3 + turn_error / 1.0
        result["curve_shake"] = rms(fast_part([t["rate"] for t in ticks]))
    if "turn" in parts:
        ticks = parts["turn"]
        wanted = ramp([t["turn"] for t in ticks], parameters["yaw_acc"])
        error = [abs(w - math.radians(t["yaw"])) for w, t in zip(wanted, ticks)]
        result["turn_error"] = sum(error) / len(error) / max(0.2, max(map(abs, wanted)))
        result["turn_shake"] = rms(fast_part([t["rate"] for t in ticks]))
    return result


def score(metrics, baseline):
    """1.0 is as good as the baseline, smaller is better. A geometric mean, so that one metric that
    scatters a lot cannot hide the others."""
    total = weights = 0.0
    for name, value in metrics.items():
        weight, floor = METRICS[name]
        total += weight * math.log(max(value, floor) / max(baseline[name], floor))
        weights += weight
    return math.exp(total / weights)


def mean(values):
    return sum(values) / len(values)


def clearly_better(new, old):
    """True if the difference is larger than what the spread of the trials explains."""
    spread = sum((v - mean(group)) ** 2 for group in (new, old) for v in group)
    variance = spread / max(1, len(new) + len(old) - 2)
    return mean(old) - mean(new) > math.sqrt(variance * (1 / len(new) + 1 / len(old)))


def plan():
    """24 trials with a low (-1) or high (+1) value for each of 11 parameters. Every pair of
    parameters meets in all combinations equally often. The second half mirrors the first, which
    keeps effects of two parameters together out of the effects of single ones."""
    row = [1, 1, -1, 1, 1, 1, -1, -1, -1, 1, -1]
    first = [row[-i:] + row[:-i] for i in range(11)] + [[-1] * 11]
    trials = first + [[-level for level in trial] for trial in first]
    random.Random(1).shuffle(
        trials
    )  # slow changes such as the battery must not look like an effect
    return trials


def effects(levels, results):
    """Difference between high and low value for each parameter, and its uncertainty."""
    count = len(results)
    found = [
        2 * sum(row[k] * r for row, r in zip(levels, results)) / count for k in range(len(FACTORS))
    ]
    average = mean(results)
    residuals = [
        r - average - sum(level * effect / 2 for level, effect in zip(row, found))
        for row, r in zip(levels, results)
    ]
    variance = sum(e * e for e in residuals) / max(1, count - len(FACTORS) - 1)
    return found, 2 * math.sqrt(variance / count)


class Session:
    """Everything on disk. Each write is complete before the robot moves on."""

    def __init__(self, folder):
        self.folder = folder
        folder.mkdir(parents=True, exist_ok=True)
        self.raw = (folder / "raw.log").open("a", encoding="utf-8")
        self.state = {
            "best": dict(START),
            "baseline": None,
            "runs": [],
            "references": [],
            "duel": [[], []],
            "chosen": None,
            "finished": False,
        }
        if (folder / "state.json").exists():
            self.state.update(json.loads((folder / "state.json").read_text()))

    @staticmethod
    def last_unfinished(parent=None):
        for folder in sorted((parent or FOLDER).glob("20*"), reverse=True):
            state = folder / "state.json"
            if state.exists() and not json.loads(state.read_text())["finished"]:
                return folder
        return None

    def log(self, line):
        self.raw.write(f"{time.time():.3f} {line}\n")

    def save(self):
        self.raw.flush()
        os.fsync(self.raw.fileno())
        new = self.folder / "state.new"
        with new.open("w") as file:
            json.dump(self.state, file, indent=1)
            file.flush()
            os.fsync(file.fileno())
        new.replace(self.folder / "state.json")  # never half written

    def entries(self):
        file = self.folder / "trials.jsonl"
        return [json.loads(line) for line in file.open()] if file.exists() else []

    def add_trial(self, entry):
        with (self.folder / "trials.jsonl").open("a", encoding="utf-8") as file:
            file.write(json.dumps(entry) + "\n")
            file.flush()
            os.fsync(file.fileno())


class Tuner:
    stand_time = 3.0  # [s]

    takes_over = True  # False: the person drives in the web app

    def __init__(self, session, voice, keyboard):
        self.session, self.voice, self.keyboard = session, voice, keyboard
        self.robot, self.state, self.next_tick, self.active = None, "0", 0, {}
        self.live, self.position, self.previous, self.missing = [], 0.0, None, 0

    # --- connection ---------------------------------------------------------------------------

    def connect(self):
        while True:
            try:
                self.robot = Robot(self._handle)
                if self.takes_over:
                    self.robot.send("disarm")
                    self.robot.wait_for("arm/disarm:")
                self.robot.send(f"stream {self.next_tick}")  # also what was missed before
                self.robot.wait_for("stream from")
                self.active = {}
                return
            except OSError as error:
                print(f"\r\033[K{error}, neuer Versuch ...", flush=True)
                self.check_keys()
                time.sleep(1)

    def say_while_connected(self, text, seconds=4.0):
        """The robot disarms if it hears nothing for a second, so keep talking to it."""
        self.voice.say(text)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.robot.lines()

    def check_keys(self):
        if self.keyboard.off():
            raise Stopped

    def listen(self):
        self.check_keys()
        self.robot.lines(0.02)

    def _handle(self, line):
        """Saves every line at once, collects the ticks and watches the robot's state."""
        self.session.log(line)
        if "set: unknown parameter" in line:  # all sets of values would be the same
            raise SystemExit(
                "Der Roboter kennt einen der Werte nicht. Bitte die Firmware erneuern."
            )
        state = re.search(r" state (\d) pitch", line)
        if state:
            self.state = state[1]
        restart = re.search(r"stream from (\d+)", line)
        if restart:  # smaller than before if the robot was restarted
            self.next_tick = int(restart[1])
        for number, tick in decode(line):
            if number >= self.next_tick:
                self.missing += number - self.next_tick
                self.next_tick = number + 1
                self.live.append(tick)
                self._track(tick)

    def _track(self, tick):
        if self.previous:
            counts = sum(
                (tick[side] - self.previous[side] + 32768) % 65536 - 32768
                for side in ("left_ticks", "right_ticks")
            )
            self.position += METRES_PER_COUNT * counts / 2
        self.previous = tick

    def use(self, parameters):
        for name, value in parameters.items():
            if self.active.get(name) != value:
                self.robot.send(f"set {name} {value:.5f}")
                self.active[name] = value

    # --- movements ----------------------------------------------------------------------------

    def start(self):
        """Gets the robot balancing, from lying on its edge or held upright."""
        self.voice.say("Leg den Roboter auf die vordere Kante und mach Platz. Dann Leertaste.")
        self.keyboard.space = False
        while True:
            self.listen()
            if not self.keyboard.space:
                continue
            self.keyboard.space = False
            self.robot.send("disarm")
            self.robot.wait_for("arm/disarm:")
            self.use(self.session.state["best"])
            lying = lies_still(self.robot)
            self.voice.say("Er steht selbst auf." if lying else "Aufrecht halten.")
            self.wait(2.0, watch=False)
            self.robot.send("standup" if lying else "arm")
            end = time.monotonic() + 8
            while time.monotonic() < end and self.state != "2":
                self.listen()
            self.live, self.position, self.previous = [], 0.0, None
            try:
                self.run_for(3.0)
                return
            except Fallen:
                self.voice.say(
                    "Das hat nicht geklappt. Bitte noch einmal hinlegen, dann Leertaste."
                )

    def wait(self, seconds, watch=True):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.listen()
            if watch and self.state != "2":
                raise Fallen

    def run_for(self, seconds, command=None):
        """Lets the robot run for this time by its own clock and returns the ticks."""
        first = len(self.live)
        if command:
            self.robot.send(command)
        last_progress, seen = time.monotonic(), first
        while len(self.live) - first < seconds / TICK:
            self.listen()
            if len(self.live) > seen:
                last_progress, seen = time.monotonic(), len(self.live)
            if self.state in "03" and time.monotonic() - last_progress > 0.3:
                raise Fallen
            if time.monotonic() - last_progress > 2.5:
                raise ConnectionError("Keine Messwerte mehr")
            recent = self.live[max(first, len(self.live) - 80) :]
            if len(recent) >= 80 and (
                abs(recent[-1]["pitch"]) > SAFE_TILT or rms(t["rate"] for t in recent) > SAFE_SHAKE
            ):
                return None
        return self.live[first:]

    def come_back(self):
        """Drives back to the start so that the robot does not wander off over many trials."""
        for _ in range(8):
            if abs(self.position) < 0.12:
                break
            speed = -math.copysign(0.15, self.position)
            self.run_for(min(1.5, abs(self.position) / 0.15), f"drive {speed} 0")
            self.run_for(1.0, "drive 0 0")

    def trial(self, parameters, parts, note):
        """Runs the parts with these parameters and returns the metrics, or None if unstable."""
        self.live = []
        self.use(parameters)
        speed = parameters["max_vel"]
        plan = {
            "stand": [(self.stand_time, None)],
            "push+": [(2.0, "push 0.35 50")],
            "push-": [(2.0, "push -0.35 50")],
            "drive": [
                (1.4, f"drive {speed} 0"),
                (1.4, "drive 0 0"),
                (1.4, f"drive {-speed} 0"),
                (1.4, "drive 0 0"),
            ],
            "long": [
                (2.2, f"drive {speed} 0"),
                (1.8, "drive 0 0"),
                (2.2, f"drive {-speed} 0"),
                (1.8, "drive 0 0"),
            ],
            "turn": [(1.0, "drive 0 1.5"), (1.0, "drive 0 -1.5"), (0.8, "drive 0 0")],
            "tap": [
                (seconds, f"drive {command * speed} 0")
                for command in (-1, 1)
                for seconds, command in ((0.2, command), (0.4, 0), (0.15, command), (0.7, 0))
            ],
            "curve": [
                (1.2, f"drive {speed} 1"),
                (0.7, "drive 0 0"),
                (1.2, f"drive {-speed} -1"),
                (0.7, "drive 0 0"),
            ],
        }
        ticks, stable = {}, self.run_for(0.6) is not None
        for part in parts:
            for seconds, command in plan[part] if stable else []:
                new = self.run_for(seconds, command)
                if new is None:
                    stable = False
                    break
                ticks.setdefault(part, []).extend(new)
        metrics = evaluate(ticks, parameters) if stable else None
        hit = bumped(self.live)
        entry = {"time": time.time(), "note": note, "parameters": parameters, "metrics": metrics}
        self.session.add_trial({**entry, "bumped": True} if hit else entry)
        if not stable:
            self.robot.send("drive 0 0")
            self.active = {}
            self.use(self.session.state["best"])  # catches it before it falls
            self.run_for(2.0)
        self.come_back()
        self.session.save()
        if hit:
            raise Bumped
        return metrics

    # --- procedure ----------------------------------------------------------------------------

    def retry(self, action):
        """Repeats an action until it was completed, whatever happens in between."""
        while True:
            try:
                if self.robot is None:
                    self.connect()
                if self.state != "2":
                    self.start()
                return action()
            except Bumped:
                self.voice.say("Hängengeblieben. Ich wiederhole den Durchgang.", wait=False)
            except Fallen:
                self.session.save()
                self.state = "0"
                self.voice.say("Umgekippt. Die Daten sind gesichert.", wait=True)
                if self.on_fall() and not bumped(self.live):
                    return None
            except OSError as error:
                self.session.save()
                self.robot, self.state = None, "0"
                self.voice.say("Verbindung verloren. Die Daten sind gesichert.", wait=True)
                print(error)

    falls_count_as_result = False

    def on_fall(self):
        return self.falls_count_as_result

    def measure(self, parameters, parts, note, may_fall=False):
        self.falls_count_as_result = may_fall
        metrics = self.retry(lambda: self.trial(parameters, parts, note))
        if metrics is None and not may_fall:  # unstable with the good values: try again
            metrics = self.retry(lambda: self.trial(parameters, parts, note)) or None
            if metrics is None:
                raise Stopped("Schon die Startwerte sind nicht stabil")
        return metrics

    def baseline(self):
        state = self.session.state
        if state["baseline"] is None:
            self.voice.say("Ich messe zuerst den jetzigen Stand.")
            runs = [self.measure(state["best"], ALL_PARTS, "baseline") for _ in range(2)]
            state["baseline"] = {name: sum(r[name] for r in runs) / 2 for name in METRICS}
            self.session.save()

    def reference(self):
        """Measures the current values. Much worse than at the start means that something broke."""
        while True:
            state = self.session.state
            value = score(self.measure(state["best"], ALL_PARTS, "Kontrolle"), state["baseline"])
            if value < BROKEN:
                return value
            self.robot.send("disarm")
            self.state = "0"
            self.voice.say("Plötzlich viel unruhiger. Bitte Räder und Kabel prüfen.", wait=True)

    def screen(self):
        """Runs the plan. Every sixth trial is a check with the current values."""
        state, trials = self.session.state, plan()
        runs = state["runs"]
        for number in range(len(trials)):
            if number < len(runs) and runs[number] != "redo":
                continue
            if number % 6 == 0 and len(state["references"]) <= number // 6:
                state["references"].append(self.reference())
                self.session.save()
            self.voice.say(f"Durchgang {number + 1} von {len(trials)}.")
            values = {
                name: limits[level > 0]
                for (name, limits), level in zip(FACTORS.items(), trials[number])
            }
            note = f"Plan {number + 1}"
            metrics = self.measure({**state["best"], **values}, ALL_PARTS, note, may_fall=True)
            runs[number : number + 1] = [metrics]
            self.session.save()

    def choose(self):
        """Takes the better value of each parameter with a clear effect on the overall score."""
        state, trials = self.session.state, plan()
        stable = [math.log(score(m, state["baseline"])) for m in state["runs"] if m]
        worst = max(stable) + 0.3
        results = [math.log(score(m, state["baseline"])) if m else worst for m in state["runs"]]
        found, uncertainty = effects(trials, results)
        chosen = dict(state["best"])
        unstable = sum(m is None for m in state["runs"])
        print(f"\r\033[KAlle Werte zusammen, {len(results)} Durchgänge, {unstable} instabil:")
        print(f"  {'Wert':12} {'klein':>6} {'groß':>6}   Wirkung des großen Werts auf die Note")
        for (name, limits), effect in sorted(zip(FACTORS.items(), found), key=lambda x: -abs(x[1])):
            clear = abs(effect) > uncertainty
            if clear:
                chosen[name] = limits[effect < 0]
            text = f"{100 * (math.exp(effect) - 1):+5.1f} % ± {100 * uncertainty:.1f}"
            text += f"  -> {chosen[name]:g}" if clear else "  (unklar, bleibt)"
            print(f"  {name:12} {limits[0]:6g} {limits[1]:6g}   {text}")
        state["chosen"] = chosen
        self.session.save()

    def confirm(self, rounds=5):
        """The recommended values have to win against the current ones, in turns."""
        state = self.session.state
        old, new = state["duel"]
        while len(new) < rounds:
            self.voice.say(f"Vergleich, Runde {len(new) + 1} von {rounds}.")
            if len(old) == len(new):
                old.append(self.measure(state["best"], ALL_PARTS, "Vergleich: bisher"))
                self.session.save()
            metrics = self.measure(state["chosen"], ALL_PARTS, "Vergleich: neu", may_fall=True)
            if metrics is None:
                print("\r\033[K  Die neuen Werte sind nicht stabil, es bleibt bei den bisherigen.")
                return
            new.append(metrics)
            self.session.save()
        self.show(old, new)
        before, after = ([score(m, state["baseline"]) for m in side] for side in (old, new))
        won = clearly_better(after, before)
        print(
            f"  Gesamtnote {mean(before):.2f} -> {mean(after):.2f}: "
            + ("NEU GEWINNT" if won else "kein klarer Gewinn, es bleibt bei den bisherigen Werten")
        )
        if won:
            state["best"] = state["chosen"]
            self.session.save()

    def duel(self, changes, rounds=5):
        """Current and changed values in turns. Shows every metric, because the overall score hides
        clear differences behind the metrics that scatter most."""
        best, runs = self.session.state["best"], ([], [])
        candidate = {**best, **changes}
        for number in range(rounds):
            self.voice.say(f"Runde {number + 1} von {rounds}.")
            runs[0].append(self.measure(best, ALL_PARTS, "duel: bisher"))
            metrics = self.measure(candidate, ALL_PARTS, "duel: neu", may_fall=True)
            if metrics is None:
                print("\r\033[K  Die neuen Werte sind nicht stabil.")
                return
            runs[1].append(metrics)
        self.show(*runs)

    def show(self, old_runs, new_runs):
        """Table of every metric. The overall score alone hides where a change helps or hurts."""
        lines = [f"{'Messwert':14} {'bisher':>14} {'neu':>14}"]
        for name in METRICS:
            old, new = ([metrics[name] for metrics in side] for side in (old_runs, new_runs))
            spread = [
                math.sqrt(sum((v - mean(g)) ** 2 for v in g) / (len(g) - 1)) for g in (old, new)
            ]
            error = math.sqrt((spread[0] ** 2 + spread[1] ** 2) / len(old_runs))
            verdict = "etwa gleich"
            if abs(mean(new) - mean(old)) > 2 * error:
                verdict = "BESSER" if mean(new) < mean(old) else "schlechter"
            lines.append(
                f"{name:14} {mean(old):7.2f} ±{spread[0]:5.2f} "
                f"{mean(new):7.2f} ±{spread[1]:5.2f}  {verdict}"
            )
        (self.session.folder / "report.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
        print("\r\033[K" + "\n".join(lines))

    def by_hand(self):
        """Real pushes: only recorded and shown, since they are never the same twice."""

        def action():
            self.voice.say("Jetzt bist du dran. Stups ihn dreimal leicht an, mit kurzen Pausen.")
            self.live = []
            ticks = self.run_for(20.0)
            peak = max(abs(t["pitch"]) for t in ticks) if ticks else math.inf
            self.session.add_trial({"time": time.time(), "note": "von Hand", "peak": peak})
            print(f"\r\033[K  Stupse von Hand: größter Ausschlag {peak:.1f} Grad")
            return True

        self.falls_count_as_result = True
        self.retry(action)

    def finish(self):
        state = self.session.state
        changes = {n: v for n, v in state["best"].items() if v != START[n]}
        print(
            "\r\033[KBeste Werte: "
            + (", ".join(f"{n}={v:g}" for n, v in changes.items()) or "unverändert")
        )
        state["finished"] = True
        self.session.save()


ALL_PARTS = ("stand", "push+", "push-", "drive", "tap", "turn", "curve")


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--new", action="store_true", help="do not continue an unfinished session")
    parser.add_argument("--measure", action="store_true", help="measure only, change nothing")
    parser.add_argument("--duel", nargs="+", metavar="NAME=VALUE", help="compare with these values")
    parser.add_argument("--quiet", action="store_true", help="print only, do not speak")
    options = parser.parse_args()

    folder = None if options.new or options.measure or options.duel else Session.last_unfinished()
    if folder:
        print(f"Setze {folder.name} fort.")
    session = Session(folder or FOLDER / datetime.datetime.now().strftime("%Y-%m-%d_%H%M%S"))
    session.save()
    voice = Voice(not options.quiet)
    with Keyboard() as keyboard:
        tuner = Tuner(session, voice, keyboard)
        try:
            if options.duel:
                changes = {
                    name: float(value) for name, value in (c.split("=") for c in options.duel)
                }
                if not changes.keys() <= START.keys():
                    raise Stopped(f"Unbekannter Wert, möglich sind: {', '.join(START)}")
                session.state["finished"] = True  # nothing to continue
                tuner.duel(changes)
            else:
                tuner.baseline()
            if options.measure:
                session.state["finished"] = True
                for name, value in session.state["baseline"].items():
                    print(f"\r\033[K{name:14} {value:8.2f}")
            elif not options.duel:
                tuner.screen()
                tuner.choose()
                tuner.confirm()
                tuner.by_hand()
                tuner.finish()
            text = "Aus."
        except Stopped as stopped:
            text = str(stopped) or "Angehalten. Alles ist gesichert, du kannst später weitermachen."
        except KeyboardInterrupt:
            text = "Angehalten. Alles ist gesichert, du kannst später weitermachen."
        finally:
            if tuner.robot:
                try:
                    if session.state["finished"]:
                        tuner.say_while_connected(
                            "Fertig. Gleich schalte ich aus, bitte festhalten."
                        )
                    tuner.robot.send("disarm")
                    tuner.active = {}
                    tuner.use(session.state["best"])  # not the values of the last trial
                    tuner.robot.wait_for(f"set {list(session.state['best'])[-1]}", 2.0)
                except OSError:
                    pass
            session.save()
    voice.say(text, wait=True)
    print(f"Fehlende Messwerte: {tuner.missing}")
    print(f"Daten: {session.folder}")


if __name__ == "__main__":
    main()
