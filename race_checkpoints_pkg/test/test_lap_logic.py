import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from race_checkpoints_pkg.lap_logic import LapTracker  # noqa: E402


def run(seq, **kw):
    tr = LapTracker(**kw)
    out = [tr.on_marker(lbl, t) for lbl, t in seq]
    return tr, out


def lap(t0, a, b, c, g):
    """One clean lap starting at t0 with the given section times."""
    return [('START', t0), ('A', t0 + a), ('B', t0 + a + b), ('C', t0 + a + b + c), ('GOAL', t0 + a + b + c + g)]


def test_three_clean_laps_finish_and_stop():
    seq = lap(0, 3, 3, 3, 3) + lap(14, 3, 3, 2, 3) + lap(27, 3, 3, 3, 4) + [('START', 45), ('A', 47)]
    tr, out = run(seq)
    assert out[0] == 'race_started' and out[4] == 'lap_finished'
    assert out[5] == 'lap_started'
    assert out[14] == 'race_finished'
    assert out[15:] == ['ignored_done', 'ignored_done']
    assert tr.done and len(tr.laps) == 3 and all(l['valid'] for l in tr.laps)
    assert [l['lap_time_s'] for l in tr.laps] == [12, 11, 13]
    assert tr.best_valid_lap()['lap'] == 2


def test_quick_test_one_lap_start_then_goal_is_invalid():
    tr, out = run([('START', 0), ('GOAL', 9)], laps_target=1)
    assert out == ['race_started', 'lap_finished'] and not tr.done   # invalid lap: does not count
    l = tr.laps[0]
    assert not l['valid'] and l['missing'] == ['A', 'B', 'C'] and l['reached_goal']


def test_goal_too_soon_after_start_is_ignored():
    tr, out = run([('START', 0), ('GOAL', 3)], laps_target=1)
    assert out[1] == 'too_soon' and not tr.done


def test_duplicates_are_not_double_counted():
    seq = [('START', 0), ('A', 3), ('A', 3.5), ('A', 10), ('B', 11), ('C', 12), ('GOAL', 15)]
    tr, out = run(seq)
    assert out[2] == 'debounced' and out[3] == 'duplicate'
    l = tr.laps[0]
    assert l['order'] == ['A', 'B', 'C'] and l['duplicates'] == 1 and l['valid']


def test_missing_checkpoint_invalidates_lap():
    tr, _ = run([('START', 0), ('A', 3), ('C', 9), ('GOAL', 12)])
    l = tr.laps[0]
    assert not l['valid'] and l['missing'] == ['B'] and l['out_of_order'] == ['C reached before B']


def test_out_of_order_flagged():
    tr, out = run([('START', 0), ('B', 3), ('A', 6), ('C', 9), ('GOAL', 12)])
    assert out[1] == 'out_of_order'
    l = tr.laps[0]
    assert not l['valid'] and l['missing'] == [] and l['order'] == ['B', 'A', 'C']


def test_missed_goal_closed_by_next_start():
    tr, out = run([('START', 0), ('A', 3), ('B', 6), ('C', 9), ('START', 15), ('A', 18)])
    assert out[4] == 'lap_finished_goal_missed'
    l = tr.laps[0]
    assert not l['valid'] and l['missing'] == ['GOAL'] and 'Goal missed' in l['out_of_order']
    assert tr.current['lap'] == 1 and tr.current['checkpoints'][0]['label'] == 'A'   # invalid: counter stays


def test_checkpoints_between_goal_and_start_are_ignored():
    tr, out = run([('START', 0), ('A', 2), ('B', 4), ('C', 6), ('GOAL', 9), ('A', 11), ('START', 13)])
    assert out[5] == 'before_start' and out[6] == 'lap_started'
    assert tr.current['checkpoints'] == []


def test_start_marker_seen_again_right_after_start_is_ignored():
    tr, out = run([('START', 0), ('START', 4), ('A', 5)])
    assert out[1] == 'too_soon' and tr.laps == []


def test_checkpoint_or_goal_before_start_ignored():
    tr, out = run([('B', 1), ('GOAL', 1.5), ('START', 2), ('A', 4)])
    assert out[:2] == ['before_start', 'before_start'] and out[3] == 'ok'


def test_segment_averages_and_live_position_fields():
    seq = lap(0, 2, 4, 3, 3) + lap(14, 4, 4, 3, 3) + [('START', 30), ('A', 32)]
    tr, _ = run(seq)
    assert tr.segment_averages() == {'START>A': 3.0, 'A>B': 4.0, 'B>C': 3.0, 'C>GOAL': 3.0, 'GOAL>START': 2.0}
    st = tr.status(33.5)
    assert st['last_checkpoint'] == 'A' and st['since_last_s'] == 1.5 and st['next_expected'] == 'B'
    tr2, _ = run(lap(0, 2, 2, 2, 3))
    st2 = tr2.status(10)
    assert st2['current'] is None and st2['last_checkpoint'] == 'GOAL' and st2['next_expected'] == 'START'


def test_invalid_laps_do_not_count_and_get_no_time():
    seq = [('START', 0), ('GOAL', 10), ('START', 12), ('GOAL', 22), ('START', 24), ('GOAL', 34)]
    tr, _ = run(seq)
    assert not tr.done and len(tr.laps) == 3 and tr.best_valid_lap() is None
    assert all(l['lap'] == 1 and l['lap_time_s'] is None and l['elapsed_s'] == 10 for l in tr.laps)
    st = tr.status(35)
    assert st['laps_done'] == 0 and st['attempts'] == 3 and tr.results()['valid_laps'] == 0
    tr2, _ = run(seq[:2] + lap(40, 2, 2, 2, 3))          # invalid, then a valid one: that is lap 1
    assert [(l['lap'], l['valid'], l['lap_time_s']) for l in tr2.laps] == [(1, False, None), (1, True, 9)]
    assert tr2.status(60)['laps_done'] == 1


def test_start_goal_only_laps_are_valid():
    tr, out = run([('START', 0), ('GOAL', 9), ('START', 12), ('GOAL', 21)], laps_target=2, min_lap_s=3, sequence=[])
    assert out[-1] == 'race_finished' and [lap['valid'] for lap in tr.laps] == [True, True]
    assert tr.status(22)['sequence'] == []


def test_checkpoints_switched_off_mid_race():
    tr = LapTracker(laps_target=1, min_lap_s=3)
    tr.on_marker('START', 0)
    assert tr.next_expected() == 'A'
    tr.sequence = []                    # GUI: Use checkpoint A/B/C all off
    assert tr.next_expected() == 'GOAL'
    assert tr.on_marker('GOAL', 9) == 'race_finished' and tr.laps[0]['valid']



def test_strict_order_ignores_b_and_circles_until_a():
    # START, B (A missed: ignored), GOAL (ignored), START (ignored, extra circle), A, B, C, GOAL
    seq = [('START', 0), ('B', 5), ('GOAL', 12), ('START', 14), ('A', 17), ('B', 19), ('C', 22), ('GOAL', 26)]
    tr, out = run(seq, laps_target=1, min_lap_s=3, strict=True)
    assert out == ['race_started', 'ignored', 'ignored', 'ignored', 'ok', 'ok', 'ok', 'race_finished']
    l = tr.laps[0]
    assert l['valid'] and l['lap_time_s'] == 26 and l['order'] == ['A', 'B', 'C'] and l['extra_circles'] == 1
    assert l['out_of_order'] == [] and l['missing'] == []


def test_strict_order_start_goal_only_and_live_switch():
    tr = LapTracker(laps_target=2, min_lap_s=3, sequence=[], strict=True)
    assert [tr.on_marker(*e) for e in [('START', 0), ('A', 4), ('GOAL', 9)]] == ['race_started', 'unknown_label', 'lap_finished']
    tr.strict = False                   # GUI: Strict order off -> old behaviour (flags, Goal missed)
    tr.sequence = ['A']
    assert [tr.on_marker(*e) for e in [('START', 12), ('A', 16), ('START', 25)]] == ['lap_started', 'ok', 'lap_finished_goal_missed']
    assert not tr.laps[1]['valid'] and 'Goal missed' in tr.laps[1]['out_of_order']



def test_testing_document_with_strict_order_off():
    """ECE 148 testing document: wrong sequences are invalid (markers shown 4 s apart)."""
    def go(seq):
        tr = LapTracker(laps_target=20, cooldown_s=3, min_lap_s=3, strict=False)
        name = {'S': 'START', 'F': 'GOAL'}
        out = [tr.on_marker(name.get(m, m), 4.0 * k) for k, m in enumerate(seq.split())]
        return tr, out
    tr, _ = go('S A B C F')
    assert len(tr.laps) == 1 and tr.laps[0]['valid']
    for seq in ('S B C F', 'S A C F', 'S A B F', 'S B A C F', 'S F'):
        tr, _ = go(seq)
        assert len(tr.laps) == 1 and not tr.laps[0]['valid'] and tr.best_valid_lap() is None, seq
    tr, out = go('S B')
    assert out[1] == 'out_of_order' and tr.status(8)['current']['invalid']          # invalid when B appears
    tr, _ = go('A B C F')
    assert not tr.started and tr.laps == []
    tr, _ = go('S A B C')
    assert tr.laps == [] and tr.current is not None
    tr, out = go('S S A A B C F')                                                     # repeats: one valid lap
    assert out[1] == 'repeat_start' and len(tr.laps) == 1 and tr.laps[0]['valid'] and tr.laps[0]['lap_time_s'] == 24
    tr, _ = go('S A B C F S A B C F')
    assert len(tr.laps) == 2 and all(l['valid'] for l in tr.laps)


def test_strict_order_reports_the_last_ignored_marker():
    tr = LapTracker(laps_target=1, min_lap_s=3, strict=True)
    tr.on_marker('START', 0)
    tr.on_marker('B', 5)
    ig = tr.status(7)['last_ignored']
    assert ig['label'] == 'B' and ig['waiting_for'] == 'A' and ig['age_s'] == 2


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('ok', name)
