import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from race_checkpoints_pkg.lap_logic import LapTracker  # noqa: E402


def run(seq, **kw):
    tr = LapTracker(**kw)
    out = [tr.on_marker(lbl, t) for lbl, t in seq]
    return tr, out


def test_three_clean_laps_finish_and_stop():
    seq = [('START', 0), ('A', 3), ('B', 6), ('C', 9), ('START', 12),
           ('A', 15), ('B', 18), ('C', 21), ('START', 23),
           ('A', 26), ('B', 29), ('C', 32), ('START', 36), ('A', 39)]
    tr, out = run(seq)
    assert out[0] == 'race_started'
    assert out[4] == 'lap_finished'
    assert out[12] == 'race_finished'
    assert out[13] == 'ignored_done'
    assert tr.done and len(tr.laps) == 3
    assert all(lap['valid'] for lap in tr.laps)
    assert [lap['lap_time_s'] for lap in tr.laps] == [12, 11, 13]
    assert tr.best_valid_lap()['lap'] == 2


def test_duplicates_are_not_double_counted():
    seq = [('START', 0), ('A', 3), ('A', 3.5), ('A', 10), ('B', 11), ('C', 12), ('START', 15)]
    tr, out = run(seq)
    assert out[2] == 'debounced'           # same pass
    assert out[3] == 'duplicate'           # seen again later in the same lap
    lap = tr.laps[0]
    assert lap['order'] == ['A', 'B', 'C'] and lap['duplicates'] == 1 and lap['valid']


def test_missing_checkpoint_invalidates_lap():
    tr, _ = run([('START', 0), ('A', 3), ('C', 9), ('START', 12)])
    lap = tr.laps[0]
    assert not lap['valid'] and lap['missing'] == ['B']
    assert lap['out_of_order'] == ['C reached before B']


def test_out_of_order_flagged():
    tr, out = run([('START', 0), ('B', 3), ('A', 6), ('C', 9), ('START', 12)])
    assert out[1] == 'out_of_order'
    lap = tr.laps[0]
    assert not lap['valid'] and lap['missing'] == [] and lap['order'] == ['B', 'A', 'C']


def test_start_marker_seen_again_right_after_start_is_ignored():
    tr, out = run([('START', 0), ('START', 4), ('A', 5)])
    assert out[1] == 'too_soon' and tr.laps == []


def test_checkpoint_before_start_ignored():
    tr, out = run([('B', 1), ('START', 2), ('A', 4)])
    assert out[0] == 'before_start' and out[2] == 'ok'


def test_segment_averages_and_live_position_fields():
    seq = [('START', 0), ('A', 2), ('B', 6), ('C', 9), ('START', 12),
           ('A', 16), ('B', 20), ('C', 23), ('START', 26), ('A', 28)]
    tr, _ = run(seq)
    assert tr.segment_averages() == {'START>A': 3.0, 'A>B': 4.0, 'B>C': 3.0, 'C>START': 3.0}
    st = tr.status(29.5)
    assert st['current']['last_checkpoint'] == 'A' and st['current']['since_last_s'] == 1.5
    assert st['segment_avg_s']['A>B'] == 4.0


def test_invalid_laps_still_count_toward_three():
    seq = [('START', 0), ('START', 10), ('START', 20), ('START', 30)]
    tr, _ = run(seq)
    assert tr.done and len(tr.laps) == 3 and tr.best_valid_lap() is None
    assert tr.results()['valid_laps'] == 0


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('ok', name)
