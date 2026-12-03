import os
import shutil
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from race_checkpoints_pkg.track_calib import RingCalibrator, circ_mean, suggest_layout  # noqa: E402
from race_checkpoints_pkg.track_layout import LayoutError  # noqa: E402

LABELS = ['START', 'A', 'B', 'C', 'GOAL']
TMP = os.path.join(os.path.dirname(__file__), '_tmp_calib')


def drive(cal, laps, period=10.0, spots=None, t0=100.0, jitter=()):
    """Feed `laps` learned circles: START every `period` s, other markers at their spot (fraction of the
    circle). A slow warm-up circle (standing start, never learned) is driven first."""
    spots = spots or {'GOAL': 0.9}
    cal.on_marker('START', t0 - 1.4 * period)
    cal.on_marker('GOAL', t0 - 0.05 * period)      # way off: would spoil the average if it were learned
    t = t0
    for k in range(laps):
        p = period * (1 + (jitter[k % len(jitter)] if jitter else 0))
        cal.on_marker('START', t)
        for lbl, f in sorted(spots.items(), key=lambda kv: kv[1]):
            cal.on_marker(lbl, t + f * p)
        t += p
    cal.on_marker('START', t)
    return t


def test_learns_period_and_marker_spots():
    cal = RingCalibrator()
    drive(cal, 3, spots={'A': 0.3, 'GOAL': 0.9}, jitter=(0.05, -0.05, 0.0))
    st = cal.status(0)
    assert abs(st['period_s'] - 10.0) < 0.6 and st['circles'] == 3
    assert abs(st['learned']['A']['frac'] - 0.3) < 0.01 and st['learned']['A']['n'] == 3
    assert abs(st['learned']['GOAL']['frac'] - 0.9) < 0.01


def test_nothing_learned_from_a_broken_circle():
    cal = RingCalibrator(max_period_s=60)
    cal.on_marker('START', 0.0)
    cal.on_marker('GOAL', 9.0)
    cal.on_marker('START', 500.0)                   # car was stopped in between: not a circle
    assert cal.status(500)['circles'] == 0 and cal.status(500)['learned'] == {}
    cal.on_marker('START', 501.0)                   # too short to be a circle (START seen twice)
    assert cal.status(501)['circles'] == 0


def test_standing_start_and_stopped_circles_are_skipped():
    cal = RingCalibrator()
    drive(cal, 3, spots={'A': 0.2})
    assert cal.status(0)['circles'] == 3
    cal.on_marker('START', 1000.0)                 # car stopped after the race, new race: gap way too long
    cal.on_marker('A', 1003.0)
    cal.on_marker('START', 1014.0)                 # slow warm-up circle: not learned
    assert cal.status(0)['circles'] == 3
    cal.on_marker('A', 1016.0)
    cal.on_marker('START', 1035.0)                 # 21 s, more than 1.5x the usual 10 s: START missed
    assert cal.status(0)['circles'] == 3
    assert abs(cal.status(0)['learned']['A']['frac'] - 0.2) < 0.01


def test_circular_mean_wraps():
    m, sp = circ_mean([0.98, 0.02])
    assert min(m, 1 - m) < 1e-9 and sp < 0.05


def test_live_car_position_from_last_marker():
    cal = RingCalibrator()
    t = drive(cal, 2, spots={'GOAL': 0.9})          # ends with START at t
    assert abs(cal.status(t + 2.5)['car']['frac'] - 0.25) < 1e-6
    cal.on_marker('GOAL', t + 9.2)                  # a little late: the car snaps to GOAL's learned spot
    c = cal.status(t + 9.7)['car']
    assert c['from'] == 'GOAL' and abs(c['frac'] - 0.95) < 1e-6
    assert cal.status(t + 9.2 + 20)['car'] is None  # long without a marker: no guess
    assert RingCalibrator().status(5)['car'] is None


def test_suggest_layout_moves_seen_markers_and_spreads_the_rest():
    current = {'START': 0.11, 'A': 0.25, 'B': 0.5, 'C': 0.75, 'GOAL': 0.95}
    learned = {'START': {'frac': 0.0}, 'GOAL': {'frac': 0.8}}
    pos, moved = suggest_layout(current, LABELS, learned)
    assert moved == ['GOAL'] and pos['START'] == 0.11 and abs(pos['GOAL'] - 0.91) < 1e-9
    assert [pos[l] for l in 'ABC'] == [0.25, 0.5, 0.75]          # still in order: unchanged
    pos, _ = suggest_layout(current, LABELS, {'GOAL': {'frac': 0.3}})
    rel = [(pos[l] - 0.11) % 1 for l in LABELS]
    assert rel == sorted(rel) and abs(rel[-1] - 0.3) < 1e-9       # A, B, C squeezed before GOAL
    try:
        suggest_layout(current, LABELS, {'A': {'frac': 0.6}, 'B': {'frac': 0.4}})
        assert False, 'out of order must be refused'
    except LayoutError:
        pass


def test_learning_survives_a_restart():
    shutil.rmtree(TMP, ignore_errors=True)
    path = os.path.join(TMP, 'ring_calib.json')
    try:
        cal = RingCalibrator(path)
        drive(cal, 2, spots={'GOAL': 0.9})
        again = RingCalibrator(path)
        assert again.status(0)['circles'] == 2 and abs(again.status(0)['learned']['GOAL']['frac'] - 0.9) < 0.01
        again.reset()
        assert RingCalibrator(path).status(0)['circles'] == 0
    finally:
        shutil.rmtree(TMP, ignore_errors=True)


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('ok', name)
