"""tools/robot.py against a fake robot: every way to stop must disarm it."""

import contextlib
import os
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
                buffer += data.replace(b" ", b"")
            except TimeoutError:
                pass
            *lines, buffer = buffer.split(b"\n")
            for line in lines:
                self.commands.append(line.decode())
                if line.startswith(b"drive"):
                    continue
                self.state = 2 if line in (b"arm", b"standup") else 0
                client.sendall(b"INF arm/disarm: ok\r\n")
            client.sendall(
                f"INF 1 state {self.state} pitch {self.pitch:+6.2f} deg rate    +0.0 deg/s "
                f"vel {self.speed:+.2f} m/s motor +0.00 +0.00 faults 0x04\r\n".encode()
            )


def run(robot, tmp_path, command, **options):
    environment = {**os.environ, "ROBOT_HOST": "127.0.0.1", "ROBOT_PORT": str(robot.port)}
    environment["ROBOT_COUNTDOWN"] = "0.5"
    environment["TMPDIR"] = str(tmp_path)
    return subprocess.Popen(
        [sys.executable, str(SCRIPT), command, "--quiet"],
        env=environment,
        stdin=subprocess.PIPE,
        **options,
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


def test_arrow_keys_drive_and_space_stops(balancing):
    robot, process = balancing
    for keys in (b"\x1b[A\x1b[A", b"\x1b[D", b" "):
        process.stdin.write(keys)
        process.stdin.flush()
        time.sleep(0.3)
    drives = [command for command in robot.commands if command.startswith("drive")]
    assert drives == ["drive0.050.00", "drive0.100.00", "drive0.100.50", "drive0.000.00"]
    assert robot.state == 2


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
