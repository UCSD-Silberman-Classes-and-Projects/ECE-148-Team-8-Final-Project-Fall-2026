import atexit
import json
import os
import shutil
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from race_checkpoints_pkg import race_settings as rs  # noqa: E402


TMP = os.path.join(os.path.dirname(os.path.abspath(__file__)), '_tmp_settings')
atexit.register(shutil.rmtree, TMP, True)


def store():
    shutil.rmtree(TMP, True)
    return rs.SettingsStore(os.path.join(TMP, 'cfg', 'race_settings.json'))


def post(st, body):
    return rs.handle_post(st, json.dumps(body).encode())


def test_validate_types_and_ranges():
    assert rs.validate({'laps_target': 5.0, 'min_lap_s': 4}) == {'laps_target': 5, 'min_lap_s': 4.0}
    for bad in ({'laps_target': 0}, {'laps_target': 2.5}, {'laps_target': True}, {'wait_for_start': 1},
                {'min_area_frac': 0.9}, {'cooldown_s': 'x'}, {'nope': 1}, {'min_lap_s': float('nan')}):
        try:
            rs.validate(bad)
        except rs.SettingsError:
            continue
        raise AssertionError(f'accepted {bad}')


def test_save_merges_persists_and_reset_clears():
    st = store()
    assert st.get()['values'] == {} and st.version == 0
    code, reply, changed = post(st, {'values': {'laps_target': 1}})
    assert code == 200 and changed and reply['values'] == {'laps_target': 1} and reply['spec']
    code, reply, _ = post(st, {'values': {'wait_for_start': False}})
    assert reply['values'] == {'laps_target': 1, 'wait_for_start': False} and st.version == 2
    again = rs.SettingsStore(st.path)                      # survives a restart of the GUI node
    assert again.get()['values'] == {'laps_target': 1, 'wait_for_start': False}
    code, reply, _ = post(st, {'reset': True})
    assert code == 200 and reply['values'] == {} and not os.path.exists(st.path)


def test_bad_post_is_rejected_and_nothing_changes():
    st = store()
    post(st, {'values': {'laps_target': 4}})
    code, reply, changed = post(st, {'values': {'laps_target': 99, 'cooldown_s': 1.0}})
    assert code == 400 and not changed and 'Laps' in reply['error']
    assert st.get()['values'] == {'laps_target': 4}
    code, _, changed = rs.handle_post(st, b'not json')
    assert code == 400 and not changed


def test_message_round_trip_and_node_split():
    st = store()
    post(st, {'values': {'laps_target': 2, 'min_area_frac': 0.01}})
    values, saved_at = rs.parse_message(rs.message(st.get()))
    assert values == {'laps_target': 2, 'min_area_frac': 0.01} and saved_at
    assert rs.for_node(values, 'lap_manager') == {'laps_target': 2}
    assert rs.for_node(values, 'detector') == {'min_area_frac': 0.01}
    # a bad value in a message is dropped, the good ones still apply
    values, _ = rs.parse_message(json.dumps({'values': {'laps_target': 0, 'cooldown_s': 2.0}}))
    assert values == {'cooldown_s': 2.0}


def test_saved_file_with_an_unknown_setting_keeps_the_rest():
    import json, os, tempfile
    from race_checkpoints_pkg.race_settings import SettingsStore
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, 'race_settings.json')
        with open(path, 'w') as f:
            json.dump({'values': {'laps_target': 5, 'no_such_setting': 1}, 'saved_at': 1.0}, f)
        store = SettingsStore(path)
        assert store.values == {'laps_target': 5} and store.load_error is None


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('ok', name)
