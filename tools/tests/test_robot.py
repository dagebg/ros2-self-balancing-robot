"""tools/robot.py against a fake robot: every way to stop must disarm it."""

import contextlib
import os
import pty
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "robot.py"


class FakeRobot:
    """Speaks the firmware's telnet protocol. Balances as soon as it is armed."""

    def __init__(self):
        self.server = socket.create_server(("127.0.0.1", 0))
        self.port = self.server.getsockname()[1]
        self.state = 0
        self.speed = 0.0
        self.pitch = 0.5
        self.commands = []
        self.beats = 0
        threading.Thread(target=self._run, daemon=True).start()

    def drives(self):
        return [command[6:] for command in self.commands if command.startswith("drive")]

    def _run(self):
        while True:
            client, _ = self.server.accept()
            client.settimeout(0.02)
            client.sendall(b"robot firmware log stream\r\n")
            with contextlib.suppress(OSError):
                self._serve(client)

    def _serve(self, client):
        buffer = b""
        while True:
            try:
                data = client.recv(100)
                if not data:
                    return
                self.beats += data.count(b" ")
                buffer += data
            except TimeoutError:
                pass
            *lines, buffer = buffer.split(b"\n")
            for line in map(bytes.lstrip, lines):
                self.commands.append(line.decode())
                if line.startswith(b"drive"):
                    continue
                if line.startswith(b"set"):
                    client.sendall(b"INF " + line + b": ok\r\n")
                    continue
                if line == b"laydown":
                    self.state = 0
                    continue
                self.state = 2 if line in (b"arm", b"standup") else 0
                client.sendall(b"INF arm/disarm: ok\r\n")
            client.sendall(
                f"INF 1 state {self.state} pitch {self.pitch:+6.2f} deg rate    +0.0 deg/s "
                f"vel {self.speed:+.2f} m/s motor +0.00 +0.00 faults 0x04\r\n".encode()
            )


def run(robot, tmp_path, *command, **options):
    environment = {**os.environ, "ROBOT_HOST": "127.0.0.1", "ROBOT_PORT": str(robot.port)}
    environment["ROBOT_COUNTDOWN"] = "0.5"
    environment["TMPDIR"] = str(tmp_path)
    return subprocess.Popen(
        [sys.executable, str(SCRIPT), *command, "--quiet"],
        env=environment,
        **{"stdin": subprocess.PIPE, **options},
    )


@pytest.fixture
def balancing(tmp_path):
    robot = FakeRobot()
    process = run(robot, tmp_path, "arm")
    end = time.time() + 10
    while robot.state != 2 and time.time() < end:
        time.sleep(0.05)
    assert robot.state == 2
    yield robot, process
    process.kill()


def test_disarm_from_another_terminal(balancing, tmp_path):
    robot, process = balancing
    assert run(robot, tmp_path, "disarm").wait(5) == 0
    assert process.wait(5) == 0
    assert robot.state == 0
    assert robot.beats > 1  # signs of life for the firmware's dead man's switch


def test_enter_disarms(balancing):
    robot, process = balancing
    process.stdin.write(b"\n")
    process.stdin.flush()
    assert process.wait(5) == 0
    assert robot.state == 0


def test_drives_while_a_key_repeats_and_then_stands_still(balancing):
    robot, process = balancing
    process.stdin.write(b"\x1b[A")
    process.stdin.flush()
    time.sleep(1.0)
    assert robot.drives() == ["0.40 0.00", "0.00 0.00"]
    assert robot.state == 2


def test_holding_and_releasing_several_keys(tmp_path):
    robot = FakeRobot()
    master, slave = pty.openpty()
    process = run(robot, tmp_path, "arm", stdin=slave, stdout=slave)
    seen = b""
    while b"\x1b[?u" not in seen:  # asks whether the terminal reports releases
        seen += os.read(master, 1000)
    os.write(master, b"\x1b[?3u")
    threading.Thread(
        target=lambda: [os.read(master, 1000) for _ in iter(int, 1)], daemon=True
    ).start()
    while robot.state != 2:
        time.sleep(0.05)
    up, up_released = b"\x1b[A", b"\x1b[1;1:3A"
    left, left_released = b"\x1b[D", b"\x1b[1;1:3D"
    for keys in (up, left, up_released, left_released, b"d", b"\x1b[O"):  # the last: focus lost
        os.write(master, keys)
        time.sleep(0.8)  # longer than a key counts as held without release events
    assert robot.drives() == [
        "0.40 0.00",  # forwards
        "0.40 1.50",  # curve to the left
        "0.00 1.50",  # turns on the spot
        "0.00 0.00",
        "0.00 -1.50",
        "0.00 0.00",
    ]
    os.write(master, b"\x1b[99;5u")  # Ctrl-C in this protocol
    assert process.wait(5) == 0
    assert robot.state == 0


def test_drives_faster_on_request(tmp_path):
    robot = FakeRobot()
    process = run(robot, tmp_path, "arm", "--speed", "0.5")
    end = time.time() + 10
    while robot.state != 2 and time.time() < end:
        time.sleep(0.05)
    process.stdin.write(b"w")
    process.stdin.flush()
    robot.speed = 0.65  # overshoots, but is not picked up
    time.sleep(1.0)
    assert "set max_vel 0.50" in robot.commands
    assert "0.50 0.00" in robot.drives()
    assert robot.state == 2
    robot.speed = 0.8
    assert process.wait(5) == 0
    assert run(robot, tmp_path, "arm", "--speed", "0.6").wait(5) != 0


def test_lies_down(balancing):
    robot, process = balancing
    time.sleep(0.3)
    process.stdin.write(b"l")
    process.stdin.flush()
    assert process.wait(5) == 0
    assert "laydown" in robot.commands


def test_picking_it_up_disarms(balancing):
    robot, process = balancing
    robot.speed = 0.7  # wheels race in the air
    assert process.wait(5) == 0
    assert robot.state == 0


@pytest.mark.parametrize(
    ("pitch", "command"), [(27.0, "standup"), (-26.0, "standup"), (1.0, "arm")]
)
def test_stands_up_by_itself_only_when_lying(tmp_path, pitch, command):
    robot = FakeRobot()
    robot.pitch = pitch
    process = run(robot, tmp_path, "arm")
    end = time.time() + 10
    while robot.state != 2 and time.time() < end:
        time.sleep(0.05)
    process.kill()
    assert robot.commands[-1] == command


def test_says_when_the_motors_have_no_power(tmp_path):
    robot = FakeRobot()
    robot.pitch = 27.0
    process = run(robot, tmp_path, "arm", stdout=subprocess.PIPE)
    while robot.state != 2:
        time.sleep(0.05)
    time.sleep(0.3)
    robot.state = 3  # the firmware gives up
    assert "Motor-Wandler" in process.communicate(timeout=5)[0].decode()


def test_disarm_without_arm_running(tmp_path):
    robot = FakeRobot()
    robot.state = 2
    assert run(robot, tmp_path, "disarm").wait(5) == 0
    assert robot.commands == ["disarm"]
    assert robot.state == 0
