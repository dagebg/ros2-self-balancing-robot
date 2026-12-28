#!/usr/bin/python3
"""Arms and disarms the robot from a computer in the same network.

tools/robot.py arm      lets the robot balance until Enter, Ctrl-C or `disarm`. Lying on the edge of
                        its chassis it stands up by itself, otherwise hold it upright.
                        Hold the arrow keys or WASD to drive and turn, let go to stand still.
                        L lays it down on its front edge and ends the program.
                        --speed 0.5 drives faster, with the same acceleration.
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
import termios
import time
import tty

HOST = os.environ.get("ROBOT_HOST", "robot.local")
PORT = int(os.environ.get("ROBOT_PORT", "23"))
COUNTDOWN = float(os.environ.get("ROBOT_COUNTDOWN", "4.5"))  # [s] as long as the voice needs
LOCK_PATH = os.path.join(tempfile.gettempdir(), "robot-arm.lock")
STATUS = re.compile(r" state (\d) pitch\s+(\S+) deg rate\s+\S+ deg/s vel\s+(\S+) m/s")
DISARMED, ARMED, BALANCING, FAULT = "0", "1", "2", "3"
START_TILT = 3.0  # [deg] the firmware starts balancing within this
LYING_TILT = (10.0, 34.0)  # [deg] range in which it can stand up by itself
DRIVE_SPEED, TURN_SPEED = 0.4, 1.5  # [m/s], [rad/s] while a key is held
# [m/s] Tested by hand. Faster, the motors have too little torque left for balancing.
MAX_SPEED = 0.5
REPEAT_TIME = 0.6  # [s] a key counts as held this long if the terminal does not report releases
# [m/s] above the wanted speed, [s]: switch off, for example when the robot is picked up
RUNAWAY_MARGIN, RUNAWAY_TIME = 0.2, 0.5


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

    def __init__(self, on_line=lambda line: None):
        self.on_line = on_line  # sees every line, also those that nobody waits for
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
        lines = [line.decode("ascii", "replace").strip() for line in complete]
        for line in lines:
            self.on_line(line)
        return lines

    def wait_for(self, text, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for line in self.lines():
                if text in line:
                    return line
        raise ConnectionError(f"Keine Antwort vom Roboter ({text})")


DIRECTIONS = {b"A": "up", b"B": "down", b"C": "right", b"D": "left"}
DIRECTIONS.update({b"w": "up", b"s": "down", b"d": "right", b"a": "left"})
# Arrow key, other key with its event (kitty keyboard protocol), focus change, plain key.
KEY_EVENT = re.compile(
    rb"\x1b(?:\[(?:1;\d+(?::(?P<arrow_event>\d))?)?|O)(?P<arrow>[ABCD])"
    rb"|\x1b\[(?P<code>\d+)(?:;(?P<modifiers>\d+)(?::(?P<event>\d))?)?u"
    rb"|\x1b\[(?P<focus>[IO])"
    rb"|(?P<plain>[\r\n wasdl1-6])"
)
UNFINISHED = re.compile(rb"\x1b(?:\[[\d;:?]*|O)?$")
RELEASED = b"3"
CTRL = 4


class Keyboard:
    """Knows which direction keys are held down.

    Plain terminals only send repeated key presses. Terminals with the kitty keyboard protocol
    (Ghostty, kitty, WezTerm, ...) also report releases, and so several keys at the same time.
    """

    def __enter__(self):
        self.open, self.buffer, self.held, self.reports_releases = True, b"", {}, False
        self.space = False  # set when the space bar was pressed
        self.lie_down = False  # set when L was pressed
        self.digit = None  # the last digit from 1 to 6
        self.terminal = termios.tcgetattr(sys.stdin) if sys.stdin.isatty() else None
        if self.terminal:
            tty.setcbreak(sys.stdin)
            print("\x1b[>3u\x1b[?1004h\x1b[?u", end="", flush=True)  # releases, focus, supported?
            if select.select([sys.stdin], [], [], 0.3)[0]:
                answer = os.read(sys.stdin.fileno(), 64)
                self.reports_releases = re.search(rb"\x1b\[\?\d+u", answer) is not None
        return self

    def __exit__(self, *_):
        if self.terminal:
            print("\x1b[<u\x1b[?1004l", end="", flush=True)
            termios.tcsetattr(sys.stdin, termios.TCSAFLUSH, self.terminal)

    def off(self):
        """Reads the keys. True if Enter or Ctrl-C was pressed."""
        off = False
        if self.open and select.select([sys.stdin], [], [], 0)[0]:
            data = os.read(sys.stdin.fileno(), 256)
            self.open = data != b""
            self.buffer += data
            unfinished = UNFINISHED.search(self.buffer)
            end = unfinished.start() if unfinished else len(self.buffer)
            for event in KEY_EVENT.finditer(self.buffer[:end]):
                off = self._handle(event) or off
            self.buffer = self.buffer[end:]
        now = time.monotonic()
        self.held = {key: until for key, until in self.held.items() if until > now}
        return off

    def _handle(self, event):
        if event["plain"] in (b"\r", b"\n"):
            return True
        if event["plain"] == b" ":
            self.space = True
        if event["plain"] and event["plain"].isdigit():
            self.digit = int(event["plain"])
        if event["focus"]:  # another window is active and gets the releases
            self.held.clear()
            return False
        key = event["arrow"] or event["plain"]
        if event["code"]:
            key = bytes([int(event["code"])]) if int(event["code"]) < 128 else b""
            if key == b"c" and (int(event["modifiers"] or 1) - 1) & CTRL:
                return True
        if key == b"l":
            self.lie_down = True
        if key in DIRECTIONS:
            if RELEASED in (event["arrow_event"], event["event"]):
                self.held.pop(DIRECTIONS[key], None)
            else:
                hold = float("inf") if self.reports_releases else REPEAT_TIME
                self.held[DIRECTIONS[key]] = time.monotonic() + hold
        return False


class Drive:
    """Turns the held keys into speed and turning rate. Without keys the robot stands still."""

    def __init__(self, robot, top_speed):
        self.robot, self.top_speed, self.speed, self.turn = robot, top_speed, 0.0, 0.0

    def update(self, held):
        speed = self.top_speed * (("up" in held) - ("down" in held))
        turn = TURN_SPEED * (("left" in held) - ("right" in held))
        if (speed, turn) != (self.speed, self.turn):
            self.speed, self.turn = speed, turn
            self.robot.send(f"drive {speed:.2f} {turn:.2f}")


def lies_still(robot, seconds=1.0):
    """True if the robot rests on the edge of its chassis, False if somebody holds it upright."""
    end, pitches = time.monotonic() + seconds, []
    while time.monotonic() < end:
        pitches += [float(match[2]) for match in map(STATUS.search, robot.lines()) if match]
    lowest, highest = min(map(abs, pitches), default=0), max(map(abs, pitches), default=0)
    return LYING_TILT[0] < lowest and highest < LYING_TILT[1] and highest - lowest < 0.5


def balance(robot, voice, keyboard, stop, drive_speed=DRIVE_SPEED):
    """Runs from arming to the end and returns the reason for the end."""
    robot.send("disarm")  # clears an old fault
    robot.wait_for("arm/disarm:")
    robot.send(f"set max_vel {drive_speed:.2f}")
    if "ok" not in robot.wait_for("set max_vel"):
        return "Das Tempo wurde nicht übernommen. Versuch es noch einmal."
    lying = lies_still(robot)
    if lying:
        voice.say("Abstand halten. Er steht selbst auf in drei, zwei, eins.")
    else:
        voice.say("Aufrecht halten. Scharf in drei, zwei, eins.")
    end = time.monotonic() + COUNTDOWN
    while time.monotonic() < end:  # keep the connection alive during the countdown
        robot.lines()
        if stop() or keyboard.off():
            return "Abgebrochen."
    robot.send("standup" if lying else "arm")
    if "ok" not in robot.wait_for("arm/disarm:"):
        return "Abgelehnt. Leg den Roboter kurz still hin und versuch es noch einmal."

    state, hint_time, fast_since, top_speed = ARMED, 0.0, None, 0.0
    drive, lying_down = Drive(robot, drive_speed), False
    while True:
        if stop() or keyboard.off():
            return "Aus."
        if keyboard.lie_down and state == BALANCING and not lying_down:
            lying_down = True
            robot.send("laydown")
            voice.say("Ich lege mich hin.")
        if not lying_down:
            drive.update(keyboard.held)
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
                return "Er liegt." if lying_down else "Der Roboter hat selbst abgeschaltet."
            state = match[1] if match[1] != DISARMED else state
            if state == ARMED and abs(pitch) > START_TILT and now - hint_time > 1.8:
                hint_time = now
                voice.say("weiter nach vorne" if pitch < 0 else "weiter nach hinten")
            if state != BALANCING or abs(speed) < drive_speed + RUNAWAY_MARGIN:
                fast_since = None
            elif fast_since is None:
                fast_since = now
            elif now - fast_since > RUNAWAY_TIME:
                return "Zu schnell. Aus."
            print(
                f"\r\033[KNeigung {pitch:+5.1f} Grad   Tempo {speed:+.2f} m/s   "
                f"Ziel {drive.speed:+.2f} m/s {drive.turn:+.1f} rad/s   ENTER = AUS ",
                end="",
            )
            sys.stdout.flush()


def arm(voice, drive_speed):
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
        with Keyboard() as keyboard:
            reason = balance(robot, voice, keyboard, lambda: bool(stopped), drive_speed)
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
    parser.add_argument(
        "--speed", type=float, default=DRIVE_SPEED, help=f"in m/s, up to {MAX_SPEED}"
    )
    arguments = parser.parse_args()
    if not 0.1 <= arguments.speed <= MAX_SPEED:
        parser.error(f"--speed: 0.1 bis {MAX_SPEED}")
    voice = Voice(not arguments.quiet)
    if arguments.command == "arm":
        arm(voice, arguments.speed)
    else:
        disarm(voice)


if __name__ == "__main__":
    main()
