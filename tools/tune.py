#!/usr/bin/python3
"""Measures how well the robot balances and drives, and tunes the controller by itself.

tools/tune.py           starts, or continues the last unfinished session
tools/tune.py --new     starts from the beginning
tools/tune.py --measure only measures the current values
tools/tune.py --duel pitch_kd=0.09 vel_kp=0.24     compares these values with the current ones

Every trial stands, gets the same push from the motors, drives and turns. One parameter is changed
at a time and only kept if three trials, taken in turns with the old value, are clearly better. All
data is on disk at once (logs/tune/...): the raw recording, one line per trial and the state to
continue from. Enter switches the robot off.
"""

import argparse
import datetime
import json
import math
import os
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
START.update({"yaw_kp": 0.12, "yaw_ki": 0.4, "friction": 0.04, "lean_ff": 1.0})
START.update({"max_vel": 0.3, "max_acc": 0.6, "max_lean": math.radians(10), "yaw_acc": 6.0})
# Parameter: (smallest, largest, step). A step below 1 is added, above 1 it is a factor.
SEARCH = {
    "pitch_kd": (0.02, 0.12, 1.3),
    "pitch_kp": (2.0, 8.0, 1.25),
    "friction": (0.0, 0.1, 0.02),
    "pitch_ki": (8.0, 45.0, 1.3),
    "vel_kp": (0.12, 0.6, 1.25),
    "vel_ki": (0.03, 0.4, 1.4),
    "yaw_kp": (0.05, 0.35, 1.35),
    "yaw_ki": (0.1, 1.5, 1.5),
}
# Tried first, all at once. They come from a model with a soft connection between motor and floor
# (foam tyres), fitted to the recordings of this robot: it needs much more damping.
CANDIDATES = (
    {"pitch_kp": 3.2, "vel_kp": 0.24, "friction": 0.02},  # best values with the loose tyres
    {"pitch_kp": 3.2, "vel_kp": 0.24, "pitch_kd": 0.07},
    {"pitch_kp": 3.2, "vel_kp": 0.24, "pitch_kd": 0.09},
    {"pitch_kp": 4.0, "vel_kp": 0.24, "pitch_kd": 0.09},
    {"pitch_kp": 4.0, "vel_kp": 0.24, "pitch_kd": 0.12, "pitch_ki": 25.0},
)
DRIVE_LEVELS = ((0.3, 0.6), (0.35, 0.8), (0.4, 1.0), (0.45, 1.2))  # max_vel, max_acc
BETTER = 0.03  # a change must improve the score by at least this share
BROKEN = 1.6  # a score this bad with the good values means that something came loose
# Metric: (weight, smallest value that still counts as a difference)
METRICS = {
    "stand_shake": (2, 1.0),  # [deg/s] rms of the pitch rate
    "stand_drift": (1, 0.03),  # [m]
    "push_peak": (1, 1.0),  # [deg]
    "push_settle": (2, 0.2),  # [s]
    "drive_error": (3, 0.05),  # mean speed error / speed
    "drive_shake": (3, 2.0),  # [deg/s] rms of the fast part of the pitch rate
    "turn_error": (2, 0.05),
    "turn_shake": (1, 2.0),
}
SAFE_TILT, SAFE_SHAKE = 15.0, 110.0  # [deg], [deg/s] rms: go back to the good values at once


class Stopped(Exception):
    """Enter was pressed."""


class Fallen(Exception):
    """The robot is not balancing any more."""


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


def fast_part(values, window=50):
    """Removes slow movements: subtracts the average over 0.25 s."""
    total, result = sum(values[:window]), []
    for i, value in enumerate(values):
        if window <= i:
            total += value - values[i - window]
        result.append(value - total / min(max(i + 1, window), len(values)))
    return result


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
    if "turn" in parts:
        ticks = parts["turn"]
        wanted = ramp([t["turn"] for t in ticks], parameters["yaw_acc"])
        error = [abs(w - math.radians(t["yaw"])) for w, t in zip(wanted, ticks)]
        result["turn_error"] = sum(error) / len(error) / max(0.2, max(map(abs, wanted)))
        result["turn_shake"] = rms(fast_part([t["rate"] for t in ticks]))
    return result


def score(metrics, baseline):
    """1.0 is as good as the baseline, smaller is better."""
    total = weights = 0.0
    for name, value in metrics.items():
        weight, floor = METRICS[name]
        total += weight * max(value, floor) / max(baseline[name], floor)
        weights += weight
    return total / weights


def mean(values):
    return sum(values) / len(values)


def clearly_better(new, old):
    """True if the difference is larger than what the spread of the trials explains."""
    spread = sum((v - mean(group)) ** 2 for group in (new, old) for v in group)
    variance = spread / max(1, len(new) + len(old) - 2)
    noise = math.sqrt(variance * (1 / len(new) + 1 / len(old)))
    return mean(old) - mean(new) > max(BETTER * mean(old), noise)


class Session:
    """Everything on disk. Each write is complete before the robot moves on."""

    def __init__(self, folder):
        self.folder = folder
        folder.mkdir(parents=True, exist_ok=True)
        self.raw = (folder / "raw.log").open("a", encoding="utf-8")
        self.state = {
            "best": dict(START),
            "baseline": None,
            "done": [],
            "candidate": 0,
            "level": 0,
            "finished": False,
        }
        if (folder / "state.json").exists():
            self.state.update(json.loads((folder / "state.json").read_text()))

    @staticmethod
    def last_unfinished():
        for folder in sorted(FOLDER.glob("20*"), reverse=True):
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

    def add_trial(self, entry):
        with (self.folder / "trials.jsonl").open("a", encoding="utf-8") as file:
            file.write(json.dumps(entry) + "\n")
            file.flush()
            os.fsync(file.fileno())


class Tuner:
    def __init__(self, session, voice, keyboard):
        self.session, self.voice, self.keyboard = session, voice, keyboard
        self.robot, self.state, self.next_tick, self.active = None, "0", 0, {}
        self.live, self.position, self.previous, self.missing = [], 0.0, None, 0

    # --- connection ---------------------------------------------------------------------------

    def connect(self):
        while True:
            try:
                self.robot = Robot(self._handle)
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
            "stand": [(3.0, None)],
            "push+": [(2.0, "push 0.35 50")],
            "push-": [(2.0, "push -0.35 50")],
            "drive": [
                (1.4, f"drive {speed} 0"),
                (1.4, "drive 0 0"),
                (1.4, f"drive {-speed} 0"),
                (1.4, "drive 0 0"),
            ],
            "turn": [(1.0, "drive 0 1.5"), (1.0, "drive 0 -1.5"), (0.8, "drive 0 0")],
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
        self.session.add_trial(
            {"time": time.time(), "note": note, "parameters": parameters, "metrics": metrics}
        )
        if not stable:
            self.robot.send("drive 0 0")
            self.active = {}
            self.use(self.session.state["best"])  # catches it before it falls
            self.run_for(2.0)
        self.come_back()
        self.session.save()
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
            except Fallen:
                self.session.save()
                self.state = "0"
                self.voice.say("Umgekippt. Die Daten sind gesichert.", wait=True)
                if self.on_fall():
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

    def scored(self, parameters, parts, note, may_fall=False):
        metrics = self.measure(parameters, parts, note, may_fall)
        return score(metrics, self.session.state["baseline"]) if metrics else math.inf

    def reference(self, name, parts):
        """The score of the best values so far, measured again and again because it varies."""
        while True:
            value = self.scored(self.session.state["best"], parts, f"{name}: bisher")
            if value < BROKEN:
                return value
            self.robot.send("disarm")
            self.state = "0"
            self.voice.say("Plötzlich viel unruhiger. Bitte Räder und Kabel prüfen.", wait=True)

    def accept(self, changes, name, parts, old):
        """Lets the changed values compete with the best ones, in turns. True if they won."""
        state, new = self.session.state, []
        candidate = {**state["best"], **changes}
        text = ", ".join(f"{key}={value:.4g}" for key, value in changes.items())
        for _ in range(3):
            new.append(self.scored(candidate, parts, text, may_fall=True))
            if mean(new) > 1.05 * mean(old):
                break  # not worth more trials
            old.append(self.reference(name, parts))
        better = len(new) == 3 and clearly_better(new, old)
        print(
            f"\r\033[K  {text}: Note {mean(new):.2f} (bisher {mean(old):.2f})"
            + ("  -> übernommen" if better else "")
        )
        if better:
            state["best"], old[:] = candidate, new
            self.session.save()
        return better

    def try_candidates(self):
        state, old = self.session.state, []
        while state["candidate"] < len(CANDIDATES):
            number = state["candidate"] + 1
            self.voice.say(f"Kandidat {number} von {len(CANDIDATES)}.")
            old = old or [self.reference("Kandidaten", BALANCE_PARTS)]
            self.accept(CANDIDATES[number - 1], "Kandidaten", BALANCE_PARTS, old)
            state["candidate"] = number
            self.session.save()

    def tune(self):
        state = self.session.state
        for name in SEARCH:
            if name in state["done"]:
                continue
            self.voice.say(f"Ich prüfe {SPOKEN[name]}.")
            parts = ("stand", "turn") if name.startswith("yaw") else BALANCE_PARTS
            old = [self.reference(name, parts)]
            for up in (True, False):
                improved = False
                while (value := self.neighbour(name, up)) is not None:
                    if not self.accept({name: value}, name, parts, old):
                        break
                    improved = True
                if improved:
                    break
            state["done"].append(name)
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
        lines = [f"{'Messwert':14} {'bisher':>14} {'neu':>14}"]
        for name in METRICS:
            old, new = ([metrics[name] for metrics in side] for side in runs)
            spread = [
                math.sqrt(sum((v - mean(g)) ** 2 for v in g) / (len(g) - 1)) for g in (old, new)
            ]
            error = math.sqrt((spread[0] ** 2 + spread[1] ** 2) / rounds)
            verdict = "etwa gleich"
            if abs(mean(new) - mean(old)) > 2 * error:
                verdict = "BESSER" if mean(new) < mean(old) else "schlechter"
            lines.append(
                f"{name:14} {mean(old):7.2f} ±{spread[0]:5.2f} "
                f"{mean(new):7.2f} ±{spread[1]:5.2f}  {verdict}"
            )
        (self.session.folder / "report.txt").write_text("\n".join(lines) + "\n")
        print("\r\033[K" + "\n".join(lines))

    def neighbour(self, name, up):
        """The next value to try, or None at the end of the range."""
        smallest, largest, step = SEARCH[name]
        value = self.session.state["best"][name]
        if step < 1:
            value += step if up else -step
        else:
            value *= step if up else 1 / step
        return round(value, 5) if smallest <= round(value, 5) <= largest else None

    def faster(self):
        """Raises speed and acceleration as long as the robot follows cleanly."""
        state = self.session.state
        while state["level"] + 1 < len(DRIVE_LEVELS):
            speed, acceleration = DRIVE_LEVELS[state["level"] + 1]
            self.voice.say(f"Jetzt schneller, {round(speed * 100)} Zentimeter pro Sekunde.")
            candidate = {**state["best"], "max_vel": speed, "max_acc": acceleration}
            runs = [self.measure(candidate, ("drive",), f"Tempo {speed}", may_fall=True)]
            if runs[0]:
                runs.append(self.measure(candidate, ("drive",), f"Tempo {speed}", may_fall=True))
            limit = 1.35 * max(state["baseline"]["drive_shake"], 5.0)
            good = all(r and r["drive_error"] < 0.35 and r["drive_shake"] < limit for r in runs)
            print(f"\r\033[K  {speed} m/s, {acceleration} m/s^2: {'gut' if good else 'zu unruhig'}")
            if not good:
                state["level"] = len(DRIVE_LEVELS)
                break
            state["best"], state["level"] = candidate, state["level"] + 1
            self.session.save()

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

    def report(self):
        state = self.session.state
        self.voice.say("Zum Schluss messe ich noch einmal alles.")
        runs = [self.measure(state["best"], ALL_PARTS, "final") for _ in range(2)]
        final = {name: sum(r[name] for r in runs) / 2 for name in METRICS}
        lines = [f"{'Messwert':14} {'vorher':>8} {'nachher':>8}"]
        lines += [f"{n:14} {state['baseline'][n]:8.2f} {final[n]:8.2f}" for n in METRICS]
        lines += [
            f"Gesamtnote (kleiner ist besser): 1.00 -> {score(final, state['baseline']):.2f}",
            "",
        ]
        lines += [f"{n:10} {START[n]:8.4g} -> {v:.4g}" for n, v in state["best"].items()]
        state["finished"] = True
        self.session.save()
        (self.session.folder / "report.txt").write_text("\n".join(lines) + "\n")
        print("\r\033[K" + "\n".join(lines))


BALANCE_PARTS = ("stand", "push+", "push-", "drive")
ALL_PARTS = (*BALANCE_PARTS, "turn")
SPOKEN = {
    "pitch_kd": "die Dämpfung",
    "pitch_kp": "die Steifigkeit",
    "friction": "die Reibung",
    "pitch_ki": "das Nachregeln",
    "vel_kp": "die Tempobremse",
    "vel_ki": "das Halten der Position",
    "yaw_kp": "das Drehen",
    "yaw_ki": "das Halten der Richtung",
}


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
                tuner.try_candidates()
                tuner.tune()
                tuner.faster()
                tuner.by_hand()
                tuner.report()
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
                except OSError:
                    pass
            session.save()
    voice.say(text, wait=True)
    print(f"Fehlende Messwerte: {tuner.missing}")
    print(f"Daten: {session.folder}")


if __name__ == "__main__":
    main()
