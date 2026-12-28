#!/usr/bin/python3
"""Repeats the same experiment many times, for statistics.

tools/series.py               starts, or continues the last unfinished series
tools/series.py --new         starts from the beginning
tools/series.py --blocks 5    fewer repetitions than the usual 10
tools/series.py --straight    without turning and curves, needs only a straight lane
tools/series.py --stand       which values stand most quietly? It stays on the spot
tools/series.py --blind       shows sets of values for standing without naming them, you give marks
tools/series.py --check       does it still drive as well with softer values while standing?
tools/series.py --feel        you drive in the web app and give marks, without knowing the values
tools/series.py --fast        how fast can it drive without overshooting?
tools/series.py --taps        many weak and strong pushes, to find play and compliance

In every run the robot stands up from the floor, stands still, gets two pushes from its motors,
drives, reacts to short commands, turns, drives a curve, returns to the start and lies down. A block
contains each set of values once, in random order, so that slow changes like the battery affect all
of them alike. Standing up and lying down always use the tuned values.

If something goes wrong, the program asks what happened. Runs that were disturbed from outside are
repeated, all others count as a result. Both stay in the data, with the answer.

Everything is on disk at once (logs/series/...). Space pauses after the current run, Enter switches
the robot off.
"""

import argparse
import contextlib
import datetime
import itertools
import json
import math
import os
import random
import statistics
import threading
import time
from pathlib import Path

from robot import MAX_SPEED, Keyboard, Voice, lies_still
from tune import (
    ALL_PARTS,
    METRES_PER_COUNT,
    START,
    TICK,
    Bumped,
    Fallen,
    Session,
    Stopped,
    Tuner,
    speeds,
)

FOLDER = Path(os.environ.get("SERIES_DIR", Path(__file__).resolve().parents[1] / "logs" / "series"))
# What differs from the tuned values.
VARIANTS = {
    "tuned": {},
    "start values": {"pitch_ki": 20.0, "friction": 0.0},
    "combination": {"pitch_kd": 0.09, "vel_kp": 0.24, "yaw_kp": 0.162, "yaw_ki": 0.6},
    "calculated": {"pitch_kp": 4.6, "pitch_kd": 0.065, "vel_kp": 0.27},
    "full feedforward": {"lean_ff": 1.0, "lean_smooth": 0.0, "max_acc": 0.6},
}
STAND_VARIANTS = {
    f"ki {ki:g}, friction {friction:g}, kd {kd:g}": {
        "stand_ki": ki,
        "stand_fric": friction,
        "pitch_kd": kd,
    }
    for ki, friction, kd in itertools.product((14.0, 20.0, 26.0), (0.0, 0.02, 0.04), (0.05, 0.065))
}
BLIND_VARIANTS = {
    "as while driving": {"stand_ki": START["pitch_ki"], "stand_fric": START["friction"]},
    "in between": {"stand_ki": 20.0, "stand_fric": 0.02},
    "quiet": {"stand_ki": 14.0, "stand_fric": 0.02},
}
CHECK_VARIANTS = {
    "same everywhere": {"stand_ki": START["pitch_ki"], "stand_fric": START["friction"]},
    "softer standing": {},
    "softer standing, calculated": VARIANTS["calculated"],
}
FAST_VARIANTS = {
    "0.4 before": {"max_vel": 0.4, "vel_lag": 0.0, "lean_ff": 0.5, "max_acc": 0.5},
    "0.5 gentle": {"max_vel": 0.5, "vel_lag": 0.5, "lean_ff": 0.5, "max_acc": 0.5},
    "0.5 brisk": {"max_vel": 0.5, "vel_lag": 0.4, "lean_ff": 0.7, "max_acc": 0.7},
    "0.5 calculated": {"max_vel": 0.5, "vel_lag": 0.5, "lean_ff": 1.0, "max_acc": 0.7},
}
KINDS = {
    "drive": VARIANTS,
    "stand": STAND_VARIANTS,
    "blind": BLIND_VARIANTS,
    "check": CHECK_VARIANTS,
    "feel": CHECK_VARIANTS,
    "fast": FAST_VARIANTS,
    "taps": {"taps": {}},
}
BLOCKS = {"drive": 10, "stand": 2, "blind": 3, "check": 6, "feel": 3, "fast": 4, "taps": 1}
FEEL_TIME = 25.0  # [s] of driving before each mark
STAND_PARTS = ("stand", "push+", "push-")
TAPS = [  # [share of full command], each 15 times in random order
    sign * strength for strength in (0.08, 0.15, 0.25, 0.35) for sign in (1, -1)
]
# What the person can answer. True: disturbed from outside, repeat the run.
CAUSES = {
    "1": ("Berührung oder Hindernis", True),
    "2": ("von allein umgefallen", False),
    "3": ("ich habe eingegriffen", True),
    "4": ("Räder gerutscht", False),
    "5": ("Kabel, Akku oder Verbindung", True),
}
STRAIGHT_PARTS = tuple(part for part in ALL_PARTS if part not in ("turn", "curve"))
LIE_DOWN_WAY = 0.17  # [m] it rolls back about this far while it lies down
ON_EDGE = (20.0, 34.0)  # [deg] tilt at which it rests on its front edge


def wrap(angle):
    return math.remainder(angle, 2 * math.pi)


def randomised(names, blocks, seed):
    rng, order = random.Random(seed), []
    for _ in range(blocks):
        order += rng.sample(names, len(names))
    return order


def stand_up_metrics(ticks):
    """From the first tick with power. Empty if the robot did not get up."""
    upright = next((i for i, tick in enumerate(ticks) if tick["pitch"] <= 0), None)
    if upright is None or len(ticks) < 2.5 / TICK:
        return {}
    return {
        "time": upright * TICK,
        "overshoot": -min(tick["pitch"] for tick in ticks[: int(1.5 / TICK)]),
        "way": sum(speeds(ticks)) * TICK,
    }


def lie_down_metrics(ticks):
    """Empty if the robot does not rest on its front edge afterwards."""
    powered = [i for i, tick in enumerate(ticks) if tick["left"] or tick["right"]]
    rest = [tick["pitch"] for tick in ticks[-20:]]
    if not powered or not ON_EDGE[0] < statistics.mean(rest) < ON_EDGE[1]:
        return {}
    off = powered[-1]
    return {
        "time": off * TICK,
        "rate": ticks[off]["rate"],
        "speed": speeds(ticks)[off],
        "way": sum(speeds(ticks)[: off + 1]) * TICK,
        "rest": statistics.mean(rest),
        "bounce": max(rest_tick["pitch"] for rest_tick in ticks[off:]) - statistics.mean(rest),
    }


def summary(entries):
    """Text with mean and standard deviation of every metric."""
    lines = []
    repeated = {e["run"]: e["time"] for e in entries if e.get("repeated")}
    entries = [  # without what was disturbed from outside
        e
        for e in entries
        if not e.get("disturbed") and (e.get("event") or e["time"] > repeated.get(e["run"], 0))
    ]
    names = sorted({e["note"] for e in entries if e.get("note")})
    marks = {}
    for entry in entries:
        if "mark" in entry:
            marks.setdefault(entry["variant"], []).append(entry["mark"])
    for name, given in sorted(marks.items(), key=lambda item: statistics.mean(item[1])):
        lines.append(f"{name}: Note {statistics.mean(given):.1f} {given}")
    groups = [(name, [e for e in entries if e.get("note") == name]) for name in names]
    groups += [(name, [e for e in entries if e.get("event") == name]) for name in ("up", "down")]
    for name, group in groups:
        good = [entry["metrics"] for entry in group if entry["metrics"]]
        lines.append(f"{name}: {len(good)} von {len(group)} gelungen")
        for metric in good[0] if good else []:
            values = [metrics[metric] for metrics in good]
            spread = statistics.stdev(values) if len(values) > 1 else 0.0
            lines.append(f"  {metric:14} {statistics.mean(values):8.3f} ± {spread:.3f}")
    return "\n".join(lines)


def last_unfinished(kind):
    for folder in sorted(FOLDER.glob("20*"), reverse=True):
        state = json.loads((folder / "state.json").read_text())
        if not state["finished"] and state.get("kind", "drive") == kind:
            return folder
    return None


class SeriesSession(Session):
    def add_trial(self, entry):
        super().add_trial({"run": self.state["done"], **entry})


class Series(Tuner):
    def __init__(self, *arguments):
        super().__init__(*arguments)
        self.kind = self.session.state["kind"]
        self.takes_over = self.kind != "feel"
        self.stand_time = {"stand": 12.0, "blind": 10.0}.get(self.kind, 6.0)  # [s]
        self.x, self.y, self.heading = 0.0, 0.0, 0.0  # [m], [rad] from the start
        self.lie_down_way = LIE_DOWN_WAY

    def _track(self, tick):
        if self.previous:
            counts = sum(
                (tick[side] - self.previous[side] + 32768) % 65536 - 32768
                for side in ("left_ticks", "right_ticks")
            )
            self.heading += math.radians(tick["yaw"]) * TICK
            self.x += METRES_PER_COUNT * counts / 2 * math.cos(self.heading)
            self.y += METRES_PER_COUNT * counts / 2 * math.sin(self.heading)
        self.previous = tick

    def note(self, **entry):
        self.session.add_trial({"time": time.time(), **entry})

    def type_in(self, question):
        """Reads a line of text and keeps the connection to the robot alive meanwhile."""
        answer = []

        def read():
            with contextlib.suppress(EOFError):
                answer.append(input(question).strip())

        self.keyboard.__exit__()  # normal typing
        thread = threading.Thread(target=read, daemon=True)
        thread.start()
        while thread.is_alive():
            time.sleep(0.02)
            if self.robot:
                try:
                    self.robot.lines()
                except OSError:
                    self.robot = None
        self.keyboard.__enter__()
        return answer[0] if answer else ""

    def ask_cause(self, text, repeat=False):
        """Asks what happened and saves it. True if the run has to be repeated."""
        self.voice.say(text + " Was ist passiert?")
        choices = "\n".join(f"  {key}  {cause}" for key, (cause, _) in CAUSES.items())
        answer = self.type_in(f"\r\033[K{choices}\n  oder kurz beschreiben: ")
        cause, repeat = CAUSES.get(answer, (answer, repeat))
        self.note(cause=cause, repeated=repeat)
        return repeat

    def ask_battery(self):
        self.note(battery=self.type_in("\r\033[KAkkuspannung in Volt (Enter = weiß nicht): "))

    def ask(self, text):
        """Waits for the space bar. The robot then lies at the start."""
        self.voice.say(text)
        self.keyboard.space = False
        while not self.keyboard.space:
            self.listen()
        self.keyboard.space = False
        self.x, self.y, self.heading = 0.0, 0.0, 0.0

    def collect(self, seconds):
        """The ticks until this time is over or the recording ends."""
        first, last_progress, seen = len(self.live), time.monotonic(), 0
        while len(self.live) - first < seconds / TICK:
            self.listen()
            if len(self.live) > seen:
                last_progress, seen = time.monotonic(), len(self.live)
            if time.monotonic() - last_progress > 1.5:
                break
        return self.live[first:]

    # --- movements ----------------------------------------------------------------------------

    def come_back(self):
        """Not after the trial, but later with the tuned values: see go_home()."""

    def turn_by(self, angle):
        if abs(angle) > math.radians(4):
            self.run_for(abs(angle) / 1.2, f"drive 0 {math.copysign(1.2, angle)}")
            self.run_for(0.7, "drive 0 0")

    def go_home(self, ahead=None):
        """To this place in front of the start [m]. By default so that the robot lies down on it."""
        ahead = self.lie_down_way if ahead is None else ahead
        straight = self.session.state["straight"]
        for _ in range(3):
            dx, dy = ahead - self.x, 0.0 if straight else -self.y
            distance = math.hypot(dx, dy)
            if distance < 0.05:
                break
            way = wrap(math.atan2(dy, dx) - self.heading)
            backwards = abs(way) > math.pi / 2
            if not straight:
                self.turn_by(wrap(way + math.pi) if backwards else way)
            speed = -0.15 if backwards else 0.15
            self.run_for(distance / 0.15, f"drive {speed} 0")
            self.run_for(0.8, "drive 0 0")
        for _ in range(3):  # on the spot, so that it stays on its lane
            self.turn_by(wrap(-self.heading))

    def stand_up(self):
        """Until it stands, also if it takes several attempts."""
        failures = 0
        while True:
            if self.state != "0":
                self.robot.send("disarm")
                self.robot.wait_for("arm/disarm:")
            if failures == 3 or not lies_still(self.robot):
                self.ask("Bitte auf die vordere Kante legen, in die Mitte. Dann Leertaste.")
                failures = 0
                continue
            self.voice.say(f"Achtung, Durchgang {self.session.state['done'] + 1}.")
            self.use(self.session.state["best"])
            self.wait(1.5, watch=False)
            self.live = []
            self.robot.send("standup")
            metrics = stand_up_metrics(self.collect(3.0))
            if metrics and self.state == "2":
                self.note(event="up", metrics=metrics)
                return
            disturbed = self.ask_cause("Er ist nicht aufgestanden.")
            self.note(event="up", metrics=None, disturbed=disturbed)
            failures += 1

    def lie_down(self):
        self.live = []
        self.robot.send("laydown")
        metrics = lie_down_metrics(self.collect(8.0))
        if metrics:  # the next time it stops this far in front of the start
            self.lie_down_way += 0.5 * (-metrics["way"] - self.lie_down_way)
        disturbed = not metrics and self.ask_cause("Das Hinlegen hat nicht geklappt.")
        self.note(event="down", metrics=metrics or None, disturbed=disturbed)
        self.session.save()

    # --- procedure ----------------------------------------------------------------------------

    def half_time(self):
        """Was this run the last one before the break in the middle?"""
        state = self.session.state
        return self.kind not in ("blind", "feel") and state["done"] + 1 == len(state["order"]) // 2

    def ask_mark(self, name):
        """The robot keeps standing with these values meanwhile, and Enter still switches it off."""
        self.voice.say("Welche Note, von 1 bis 6?")
        self.keyboard.digit = None
        while self.keyboard.digit is None:
            self.run_for(0.1)
        self.note(mark=self.keyboard.digit, variant=name)
        print(f"\r\033[KNote {self.keyboard.digit}")

    def stand(self, name):
        """One set of values on the spot. The robot lies down only half way or for a pause."""
        best, bumped, state = self.session.state["best"], False, self.session.state
        if self.state != "2":
            self.stand_up()
        self.voice.say(f"{state['done'] + 1} von {len(state['order'])}.")
        try:
            self.trial({**best, **KINDS[self.kind][name]}, STAND_PARTS, name)
            if self.kind == "blind":
                self.ask_mark(name)
        except Bumped:
            bumped = True
        self.use(best)
        self.run_for(0.5, "drive 0 0")
        last = state["done"] + 1 == len(state["order"])
        if bumped or self.keyboard.space or last or self.half_time():
            self.go_home()
            self.lie_down()
        else:
            self.go_home(ahead=0.0)
        return not (bumped and self.ask_cause("Er wurde gestört.", repeat=True))

    def drive_in_web_app(self, text):
        self.voice.say(text)
        first = self.next_tick
        while self.next_tick < first + FEEL_TIME / TICK:
            self.run_for(0.1)
        return [first, self.next_tick]

    def feel(self, name):
        """The person drives in the web app with one set of values and gives a mark here."""
        state = self.session.state
        if self.state != "2":
            self.voice.say("Lass ihn in der Web-App aufstehen.")
            while self.state != "2":
                self.listen()
        if not state.get("practised"):
            self.use({"max_vel": MAX_SPEED})
            self.drive_in_web_app("Probefahrt, sie zählt nicht. Fahr los.")
            state["practised"] = True
        self.use({**state["best"], **KINDS[self.kind][name], "max_vel": MAX_SPEED})
        ticks = self.drive_in_web_app(f"{state['done'] + 1} von {len(state['order'])}. Fahr los.")
        self.note(event="drive", variant=name, metrics=None, ticks=ticks)
        self.ask_mark(name)
        if state["done"] + 1 == len(state["order"]):
            self.voice.say("Das war die letzte. Leg ihn in der Web-App hin.")
            while self.state == "2":
                self.listen()
        return True

    def taps(self):
        """Pushes of different strength at irregular times, while the robot stands."""
        rng, sent = random.Random(self.session.state["seed"]), []
        pushes = [push for push in TAPS for _ in range(15)]
        rng.shuffle(pushes)
        self.stand_up()
        self.voice.say("Klopftest. Etwa zwei Minuten.")
        for number, push in enumerate(pushes):
            if number % 20 == 0:
                self.go_home(ahead=0.0)
                self.run_for(1.0, "drive 0 0")
            sent.append((self.next_tick, push))
            self.run_for(rng.uniform(0.5, 0.9), f"push {push} 40")
        self.note(event="taps", metrics=None, pushes=sent)  # number of the last tick before it
        self.go_home()
        self.lie_down()
        return True

    def run(self, name):
        """One complete run. False if it has to be repeated."""
        if self.kind in ("stand", "blind"):
            return self.stand(name)
        if self.kind == "feel":
            return self.feel(name)
        if self.kind == "taps":
            return self.taps()
        best, bumped = self.session.state["best"], False
        self.stand_up()
        try:
            parts = STRAIGHT_PARTS if self.session.state["straight"] else ALL_PARTS
            if self.kind == "fast":
                parts = ("long", "tap")
            self.trial({**best, **KINDS[self.kind][name]}, parts, name)
        except Bumped:
            bumped = True
        self.use(best)
        self.run_for(1.0, "drive 0 0")
        self.go_home()
        self.lie_down()
        return not (bumped and self.ask_cause("Er wurde gestört.", repeat=True))

    def procedure(self):
        state = self.session.state
        self.connect()
        self.ask_battery()
        self.ask("Leg den Roboter auf die vordere Kante, in die Mitte. Dann Leertaste.")
        while state["done"] < len(state["order"]):
            name = state["order"][state["done"]]
            try:
                if self.robot is None:
                    self.connect()
                valid = self.run(name)
            except Fallen:
                self.note(note=name, metrics=None, fell=True)
                valid = not self.ask_cause("Umgekippt.")
            except OSError as error:
                self.robot, self.state, valid = None, "0", False
                print(f"\r\033[K{error}")
                self.ask_cause("Verbindung verloren.", repeat=True)
            half_time = valid and self.half_time()
            state["done"] += valid
            self.session.save()
            if half_time:
                self.voice.say("Halbzeit.")
                self.ask_battery()
                self.ask("In die Mitte legen, dann Leertaste.")
            elif self.keyboard.space:
                self.ask("Pause. In die Mitte legen, dann Leertaste.")
        self.ask_battery()
        state["finished"] = True


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--new", action="store_true", help="do not continue an unfinished series")
    parser.add_argument("--blocks", type=int, help="runs with each set of values")
    kinds = parser.add_mutually_exclusive_group()
    kinds.add_argument("--straight", action="store_true", help="no turning, no curves")
    kinds.add_argument("--stand", action="store_true", help="which values stand most quietly")
    kinds.add_argument("--blind", action="store_true", help="you give marks without knowing")
    kinds.add_argument("--check", action="store_true", help="driving with softer standing")
    kinds.add_argument("--feel", action="store_true", help="you drive and give marks")
    kinds.add_argument("--fast", action="store_true", help="higher speed on a straight lane")
    kinds.add_argument("--taps", action="store_true", help="many weak and strong pushes")
    parser.add_argument("--quiet", action="store_true", help="print only, do not speak")
    options = parser.parse_args()

    chosen = [name for name in KINDS if getattr(options, name, False)]
    kind = chosen[0] if chosen else "drive"
    folder = None if options.new else last_unfinished(kind)
    if folder:
        print(f"Setze {folder.name} fort.")
    started = datetime.datetime.now()
    session = SeriesSession(folder or FOLDER / started.strftime("%Y-%m-%d_%H%M%S"))
    session.state.setdefault("kind", kind)
    session.state.setdefault("seed", int(started.timestamp()))
    blocks, names = options.blocks or BLOCKS[kind], list(KINDS[kind])
    session.state.setdefault("order", randomised(names, blocks, session.state["seed"]))
    session.state.setdefault("done", 0)
    session.state.setdefault("straight", options.straight or kind != "drive")
    session.save()
    voice = Voice(not options.quiet)
    with Keyboard() as keyboard:
        series = Series(session, voice, keyboard)
        try:
            series.procedure()
            text = "Fertig. Vielen Dank."
        except (Stopped, KeyboardInterrupt):
            if series.robot:
                series.robot.send("disarm")
                series.ask_cause("Angehalten.", repeat=True)
            text = "Angehalten. Alles ist gesichert, du kannst später weitermachen."
        finally:
            if series.robot:
                with contextlib.suppress(OSError):
                    series.robot.send("disarm")
                    series.use({**START, "max_vel": MAX_SPEED})  # for driving afterwards
            session.save()
    report = summary(session.entries())
    (session.folder / "report.txt").write_text(report + "\n", encoding="utf-8")
    if session.state["finished"] or kind not in ("blind", "feel"):  # else it is no longer blind
        print("\r\033[K" + report)
    print(f"Fehlende Messwerte: {series.missing}\nDaten: {session.folder}")
    voice.say(text, wait=True)


if __name__ == "__main__":
    main()
