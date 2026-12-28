"""Tests of the parts of tools/series.py that need no robot."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import series
import tune


def tick(**values):
    names = ("pitch", "rate", "yaw", "left", "right", "left_ticks", "right_ticks", "speed", "turn")
    return {**dict.fromkeys(names, 0), **values}


def test_every_block_contains_every_variant_once():
    names = list(series.VARIANTS)
    order = series.randomised(names, 10, seed=1)
    assert order == series.randomised(names, 10, seed=1)
    size = len(series.VARIANTS)
    blocks = [order[i : i + size] for i in range(0, len(order), size)]
    assert len(blocks) == 10
    assert all(sorted(block) == sorted(series.VARIANTS) for block in blocks)
    assert len({tuple(block) for block in blocks}) > 5


def test_recognises_whether_it_stood_up_and_lay_down():
    risen = [tick(pitch=max(-9.0, 27 - i)) for i in range(600)]
    assert series.stand_up_metrics(risen)["time"] == 27 * 0.005
    assert series.stand_up_metrics(risen)["overshoot"] == 9
    assert series.stand_up_metrics([tick(pitch=27.0, left=1)] * 120) == {}

    falling = [tick(pitch=i / 4, rate=50.0, left=0.2, right=0.2) for i in range(101)]
    landed = series.lie_down_metrics(falling + [tick(pitch=27.0)] * 100)
    assert landed["rate"] == 50
    assert landed["rest"] == 27
    assert series.lie_down_metrics(falling + [tick(pitch=88.0)] * 100) == {}


def test_summary_leaves_out_only_what_was_disturbed():
    entries = [
        {"time": 1, "run": 0, "event": "up", "metrics": {"time": 0.2}, "disturbed": False},
        {"time": 2, "run": 0, "note": "tuned", "metrics": {"shake": 99}},
        {"time": 3, "run": 0, "cause": "Berührung", "repeated": True},
        {"time": 4, "run": 0, "event": "up", "metrics": None, "disturbed": False},
        {"time": 5, "run": 0, "note": "tuned", "metrics": {"shake": 10}},
        {"time": 6, "run": 1, "note": "tuned", "metrics": {"shake": 12}},
        {"time": 7, "run": 2, "note": "tuned", "metrics": None, "fell": True},
        {"time": 8, "run": 2, "cause": "von allein umgefallen", "repeated": False},
        {"time": 9, "run": 3, "event": "up", "metrics": None, "disturbed": True},
    ]
    text = series.summary(entries)
    assert "tuned: 2 von 3 gelungen" in text
    assert "11.000 ± 1.414" in text
    assert "up: 1 von 2 gelungen" in text


def test_stand_series_covers_all_combinations_around_the_tuned_values():
    assert len(series.STAND_VARIANTS) == 18
    best = {name: tune.START[name] for name in ("stand_ki", "stand_fric", "pitch_kd")}
    assert best in series.STAND_VARIANTS.values()


def test_blind_series_reports_the_marks_best_first():
    entries = [
        {"time": 1, "run": 0, "mark": 4, "variant": "as while driving"},
        {"time": 2, "run": 1, "mark": 1, "variant": "quiet"},
        {"time": 3, "run": 2, "mark": 2, "variant": "quiet"},
    ]
    text = series.summary(entries)
    assert text.index("quiet: Note 1.5 [1, 2]") < text.index("as while driving: Note 4.0 [4]")
    assert tune.STAND in series.BLIND_VARIANTS.values()
