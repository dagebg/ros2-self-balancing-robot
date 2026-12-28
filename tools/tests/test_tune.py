"""The parts of tools/tune.py that do not need a robot."""

import json
import struct

import pytest
import tune


def tick(**values):
    return {**dict.fromkeys(tune.FIELDS, 0.0), **values}


def test_decodes_the_firmware_recording():
    raw = (250, -1234, 5, 1000, -1000, 32767, -32768, 200, -1500)
    line = "INF REC 41 " + struct.pack(">9h", *raw).hex() * 2
    (first, a), (second, b) = tune.decode(line)
    assert (first, second) == (41, 42)
    assert a == b
    assert a["pitch"] == 2.5
    assert a["left"] == 1.0
    assert a["turn"] == -1.5


def test_speed_survives_the_counter_overflow():
    ticks = [tick(left_ticks=n, right_ticks=n) for n in (32765, 32766, 32767, -32768, -32767)]
    assert abs(tune.speeds(ticks)[-1] - tune.METRES_PER_COUNT / tune.TICK) < 1e-9


def test_a_calmer_robot_gets_a_better_score():
    def trial(shake):
        ticks = [tick(rate=shake * (-1) ** (i // 10)) for i in range(600)]
        return tune.evaluate({"stand": ticks, "push+": ticks}, tune.START)

    baseline = {name: 5.0 for name in tune.METRICS}
    assert tune.score(trial(2.0), baseline) < tune.score(trial(8.0), baseline)


def test_scattered_results_do_not_count_as_better():
    # Scores of the same values on the real robot scatter from 1.02 to 1.28.
    assert not tune.clearly_better([1.09, 1.06, 1.22], [1.07, 1.28, 1.02])
    assert tune.clearly_better([0.80, 0.85, 0.82], [1.07, 1.28, 1.02])


def test_notices_a_bump_but_not_a_commanded_turn():
    turning = [tick(turn=1.5 * (i >= 100), yaw=min(86, max(0, i - 100) * 1.7)) for i in range(300)]
    assert not tune.bumped(turning)
    hit = [tick(yaw=0 if i < 200 else -137) for i in range(300)]
    assert tune.bumped(hit)


def test_the_plan_finds_the_effect_of_each_parameter():
    trials = tune.plan()
    assert len(trials) == 24
    assert all(sum(a[i] * a[k] for a in trials) == 0 for i in range(11) for k in range(i))
    # Two parameters matter, one pair acts together, and one trial is an outlier.
    results = [0.10 * t[2] - 0.05 * t[7] + 0.04 * t[0] * t[1] for t in trials]
    results[5] += 0.02
    found, uncertainty = tune.effects(trials, results)
    assert abs(found[2] - 0.20) < 0.01
    assert abs(found[7] + 0.10) < 0.01
    assert all(abs(e) < uncertainty for k, e in enumerate(found) if k not in (2, 7))


def test_a_session_continues_where_it_stopped(tmp_path, monkeypatch):
    monkeypatch.setattr(tune, "FOLDER", tmp_path)
    session = tune.Session(tmp_path / "2026-01-01_120000")
    session.log("a line")
    session.add_trial({"note": "first"})
    session.state["runs"].append({"stand_shake": 9.0})
    session.state["best"]["pitch_kd"] = 0.07
    session.save()

    folder = tune.Session.last_unfinished()
    again = tune.Session(folder)
    assert again.state["runs"] == [{"stand_shake": 9.0}]
    assert again.state["best"]["pitch_kd"] == 0.07
    assert json.loads((folder / "trials.jsonl").read_text())["note"] == "first"
    assert "a line" in (folder / "raw.log").read_text()

    again.state["finished"] = True
    again.save()
    assert tune.Session.last_unfinished() is None


def test_restless_is_the_share_of_the_time_in_which_it_trembles():
    calm = [2.0, -2.0] * 500
    assert tune.restless(calm) == 0
    assert tune.restless([30.0, -30.0] * 500) == 1
    assert 0.4 < tune.restless(calm + [30.0, -30.0] * 500) < 0.6


def test_stops_if_the_firmware_does_not_know_a_value(tmp_path):
    tuner = tune.Tuner(tune.Session(tmp_path / "session"), None, None)
    with pytest.raises(SystemExit, match="Firmware"):
        tuner._handle("ERR set: unknown parameter or bad value")


def test_long_drives_show_the_overshoot():
    counts = lambda speed: speed * tune.TICK / tune.METRES_PER_COUNT  # noqa: E731
    ticks, position = [], 0.0
    for sign in (1, -1):
        for real in [0.1] * 100 + [0.6] * 100 + [0.36] * 200:
            position += sign * counts(real)
            sides = dict.fromkeys(("left_ticks", "right_ticks"), round(position))
            ticks.append({"rate": 0.0, "speed": sign * 0.4, "turn": 0.0, **sides})
    metrics = tune.evaluate({"long": ticks}, {"max_vel": 0.4})
    assert metrics["speed_over"] == pytest.approx(0.5, abs=0.06)
    assert metrics["speed_low"] == pytest.approx(0.9, abs=0.06)
    assert metrics["speed_time"] == pytest.approx(0.5, abs=0.05)
