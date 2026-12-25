#!/usr/bin/python3
"""Arms and disarms the robot from a computer in the same network.

tools/robot.py arm      lets the robot balance until Enter, Ctrl-C or `disarm`. Lying on the edge of
                        its chassis it stands up by itself, otherwise hold it upright.
tools/robot.py disarm   switches the motors off, from any terminal

`arm` has to keep running: the robot disarms when it does not hear from it for a second.
"""

import argparse
import contextlib
import fcntl
import os
import re
import select
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time

HOST = os.environ.get("ROBOT_HOST", "robot.local")
PORT = int(os.environ.get("ROBOT_PORT", "23"))
COUNTDOWN = float(os.environ.get("ROBOT_COUNTDOWN", "4.5"))  # [s] as long as the voice needs
LOCK_PATH = os.path.join(tempfile.gettempdir(), "robot-arm.lock")
STATUS = re.compile(r" state (\d) pitch\s+(\S+) deg rate\s+\S+ deg/s vel\s+(\S+) m/s")
DISARMED, ARMED, BALANCING, FAULT = "0", "1", "2", "3"
START_TILT = 3.0  # [deg] the firmware starts balancing within this
LYING_TILT = (10.0, 34.0)  # [deg] range in which it can stand up by itself
RUNAWAY_SPEED, RUNAWAY_TIME = 0.5, 0.5  # [m/s], [s] for example when the robot is picked up


class Voice:
    """Speaks with the macOS command `say` where it exists and prints in any case."""

    def __init__(self, enabled):
        self.command = shutil.which("say") if enabled else None
        self.process = None

    def say(self, text, wait=False):
        print("\r\033[K" + text, flush=True)
        if self.command:
            if self.process:
                self.process.terminate()
            self.process = subprocess.Popen([self.command, "-v", "Anna", text])
            if wait:
                self.process.wait()


class Robot:
    """The firmware's telnet connection."""

    def __init__(self):
        self.socket = socket.create_connection((socket.gethostbyname(HOST), PORT), 5)
        self.buffer = b""
        self.last_heard = time.monotonic()
        self.last_beat = 0.0

    def send(self, command):
        self.socket.sendall(command.encode() + b"\n")

    def lines(self, timeout=0.05):
        """Sends the sign of life and returns the lines that arrived."""
        now = time.monotonic()
        if now - self.last_beat > 0.2:
            self.socket.sendall(b" ")
            self.last_beat = now
        if select.select([self.socket], [], [], timeout)[0]:
            data = self.socket.recv(4096)
            if not data:
                raise ConnectionError(
                    "Verbindung vom Roboter beendet (ist ein anderes Programm verbunden?)"
                )
            self.buffer += data
            self.last_heard = now
        elif now - self.last_heard > 2.0:
            raise ConnectionError("Der Roboter antwortet nicht mehr")
        *complete, self.buffer = self.buffer.split(b"\n")
        return [line.decode("ascii", "replace").strip() for line in complete]

    def wait_for(self, text, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for line in self.lines():
                if text in line:
                    return line
        raise ConnectionError(f"Keine Antwort vom Roboter ({text})")


def enter_pressed(watch):
    if watch and select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.readline() != ""
    return False


def lies_still(robot, seconds=1.0):
    """True if the robot rests on the edge of its chassis, False if somebody holds it upright."""
    end, pitches = time.monotonic() + seconds, []
    while time.monotonic() < end:
        pitches += [float(match[2]) for match in map(STATUS.search, robot.lines()) if match]
    lowest, highest = min(map(abs, pitches), default=0), max(map(abs, pitches), default=0)
    return LYING_TILT[0] < lowest and highest < LYING_TILT[1] and highest - lowest < 0.5


def balance(robot, voice, stop):
    """Runs from arming to the end and returns the reason for the end."""
    robot.send("disarm")  # clears an old fault
    robot.wait_for("arm/disarm:")
    lying = lies_still(robot)
    if lying:
        voice.say("Abstand halten. Er steht selbst auf in drei, zwei, eins.")
    else:
        voice.say("Aufrecht halten. Scharf in drei, zwei, eins.")
    end = time.monotonic() + COUNTDOWN
    while time.monotonic() < end:  # keep the connection alive during the countdown
        robot.lines()
        if stop() or enter_pressed(sys.stdin.isatty()):
            return "Abgebrochen."
    robot.send("standup" if lying else "arm")
    if "ok" not in robot.wait_for("arm/disarm:"):
        return "Abgelehnt. Leg den Roboter kurz still hin und versuch es noch einmal."

    state, hint_time, fast_since, top_speed = ARMED, 0.0, None, 0.0
    while True:
        if stop() or enter_pressed(True):
            return "Aus."
        for line in robot.lines():
            match = STATUS.search(line)
            if not match:
                continue
            now, pitch, speed = time.monotonic(), float(match[2]), float(match[3])
            if match[1] == BALANCING and state != BALANCING:
                voice.say("Läuft." if lying else "Läuft. Langsam loslassen.")
            if match[1] == BALANCING:
                top_speed = max(top_speed, abs(speed))
            if match[1] == FAULT:
                if top_speed < 0.02:
                    return "Die Räder haben sich nicht bewegt. Ist der Motor-Wandler an?"
                return "Umgekippt. Motoren sind aus."
            if match[1] == DISARMED and state == BALANCING:
                return "Der Roboter hat selbst abgeschaltet."
            state = match[1] if match[1] != DISARMED else state
            if state == ARMED and abs(pitch) > START_TILT and now - hint_time > 1.8:
                hint_time = now
                voice.say("weiter nach vorne" if pitch < 0 else "weiter nach hinten")
            if state != BALANCING or abs(speed) < RUNAWAY_SPEED:
                fast_since = None
            elif fast_since is None:
                fast_since = now
            elif now - fast_since > RUNAWAY_TIME:
                return "Zu schnell. Aus."
            print(
                f"\r\033[KNeigung {pitch:+5.1f} Grad   Tempo {speed:+.2f} m/s   ENTER = AUS ",
                end="",
            )
            sys.stdout.flush()


def arm(voice):
    lock = open(LOCK_PATH, "a+")  # noqa: SIM115 - held until the process ends
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        sys.exit("`arm` läuft schon in einem anderen Fenster.")
    lock.truncate(0)
    lock.write(str(os.getpid()))
    lock.flush()

    stopped = []
    for number in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(number, lambda *_: stopped.append(True))
    robot = None
    try:
        robot = Robot()
        reason = balance(robot, voice, lambda: bool(stopped))
    except OSError as error:
        reason = f"{error}. Ohne Verbindung schaltet sich der Roboter nach einer Sekunde ab."
    finally:
        if robot:
            with contextlib.suppress(OSError):
                robot.send("disarm")
                robot.wait_for("arm/disarm:", 1.0)
    voice.say(reason, wait=True)


def disarm(voice):
    with open(LOCK_PATH, "a+") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:  # `arm` is running and owns the connection: ask it to stop
            lock.seek(0)
            pid = int(lock.read())
            os.kill(pid, signal.SIGTERM)
            for _ in range(30):
                time.sleep(0.1)
                with contextlib.suppress(OSError):
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    print("Motoren sind aus.")
                    return
            os.kill(pid, signal.SIGKILL)  # the robot disarms when the sign of life stops
            print(
                "`arm` hat nicht reagiert und wurde beendet. Der Roboter schaltet sich nach 1 s ab."
            )
            return
    try:
        robot = Robot()
        robot.send("disarm")
        robot.wait_for("arm/disarm: ok")
    except OSError as error:
        voice.say("Nicht erreichbar. Hauptschalter aus!")
        sys.exit(str(error))
    voice.say("Motoren sind aus.")


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("command", choices=["arm", "disarm"])
    parser.add_argument("--quiet", action="store_true", help="print only, do not speak")
    arguments = parser.parse_args()
    {"arm": arm, "disarm": disarm}[arguments.command](Voice(not arguments.quiet))


if __name__ == "__main__":
    main()
