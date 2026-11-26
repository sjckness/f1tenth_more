"""raw_recorder: the presets file, preset validation, session layout, disk guard (no ROS)."""
import datetime
import json
import os

from f1tenth_logger import raw_recorder as rr
import pytest

_PRESETS = os.path.join(os.path.dirname(__file__), '..', 'config', rr.PRESETS_FILE)

# What Hydra reads (docs/analysis/_unsorted/2026-11-10_hydra-hil, section 1),
# and every odometry level of the stack.
_HYDRA_CONTRACT = ('/camera/image_raw', '/camera/camera_info',
                   '/zed2/zed_node/depth/depth_registered',
                   '/zed2/zed_node/depth/camera_info', '/tf', '/tf_static')
_ODOMETRY_LEVELS = ('/odom', '/odometry/filtered', '/ekf_global/odometry/filtered')


def _write(tmp_path, text):
    path = tmp_path / 'presets.yaml'
    path.write_text(text)
    return str(path)


def test_the_repo_presets_file_validates():
    presets = rr.load_presets(_PRESETS)
    assert 'hydra' in presets


def test_hydra_records_the_hydra_contract_every_odometry_level_and_the_svo():
    hydra = rr.load_presets(_PRESETS)['hydra']
    for topic in _HYDRA_CONTRACT + _ODOMETRY_LEVELS:
        assert topic in hydra['topics'], topic
    assert hydra['svo'] is True


def test_hydra_subscribes_the_odometry_best_effort_and_tf_deep():
    # The mission logger's QoS lessons: a RELIABLE recorder on a BEST_EFFORT
    # publisher records nothing; /tf overflows a depth-10 queue.
    hydra = rr.load_presets(_PRESETS)['hydra']
    assert set(_ODOMETRY_LEVELS) <= set(hydra['best_effort_topics'])
    assert hydra['deep_queue_topics'] == ['/tf']
    assert '/tf_static' not in hydra['best_effort_topics'] + hydra['deep_queue_topics']


def test_no_preset_records_a_viz_copy():
    for name, preset in rr.load_presets(_PRESETS).items():
        assert not [t for t in preset['topics'] if t.startswith(('/viz/', '/viz_internal/'))], name


@pytest.mark.parametrize('body, match', [
    ('presets: {}', 'non-empty'),
    ('presets: {p: {topics: []}}', 'topics is empty'),
    ('presets: {p: {topics: [scan]}}', 'invalid topic'),
    ('presets: {p: {topics: [/scan, /scan]}}', 'twice'),
    ('presets: {p: {topics: [/scan], best_effort_topics: [/odom]}}', 'not in topics'),
    ('presets: {p: {topics: [/tf], best_effort_topics: [/tf], deep_queue_topics: [/tf]}}',
     'both'),
    ('presets: {p: {topics: [/scan], svo: "yes"}}', 'svo'),
    ('presets: {p: {topics: [/scan], rate: 5}}', 'unknown keys'),
    ('presets: {"bad name": {topics: [/scan]}}', 'letters'),
])
def test_malformed_presets_are_refused(tmp_path, body, match):
    with pytest.raises(rr.PresetError, match=match):
        rr.load_presets(_write(tmp_path, body))


def test_a_missing_file_is_a_preset_error(tmp_path):
    with pytest.raises(rr.PresetError, match='cannot read'):
        rr.load_presets(str(tmp_path / 'nope.yaml'))


def test_defaults_of_a_minimal_preset(tmp_path):
    p = rr.load_presets(_write(tmp_path, 'presets: {p: {topics: [/scan]}}'))['p']
    assert p == {'description': '', 'svo': False, 'topics': ['/scan'],
                 'best_effort_topics': [], 'deep_queue_topics': []}


def test_session_dirs_are_named_by_time_and_never_reused(tmp_path):
    name = rr.session_name(datetime.datetime(2026, 11, 26, 14, 5, 9), 'hydra')
    assert name == '2026-11-26T14-05-09_hydra'
    root = str(tmp_path / 'raw')
    first = rr.new_session_dir(root, name)
    second = rr.new_session_dir(root, name)
    assert os.path.basename(first) == name
    assert os.path.basename(second) == f'{name}-2'
    assert os.path.isdir(first) and os.path.isdir(second)


def test_low_disk_only_below_a_known_floor():
    assert rr.low_disk(19.9, 20)
    assert not rr.low_disk(20.0, 20)
    assert not rr.low_disk(None, 20)


def test_free_gb_and_tree_bytes(tmp_path):
    assert rr.free_gb(str(tmp_path)) > 0
    assert rr.free_gb(str(tmp_path / 'missing')) is None
    (tmp_path / 'bag').mkdir()
    (tmp_path / 'bag' / 'a.mcap').write_bytes(b'x' * 10)
    (tmp_path / 'bag' / 'metadata.yaml').write_bytes(b'y' * 5)
    assert rr.tree_bytes(str(tmp_path / 'bag')) == 15
    assert rr.tree_bytes(str(tmp_path / 'bag' / 'a.mcap')) == 10
    assert rr.tree_bytes(str(tmp_path / 'none')) == 0


def test_manifest_write_is_atomic_json(tmp_path):
    path = str(tmp_path / 'manifest.json')
    rr.write_json_atomic(path, {'state': 'recording', 'n': 1})
    rr.write_json_atomic(path, {'state': 'complete', 'n': 2})
    with open(path) as fh:
        assert json.load(fh) == {'state': 'complete', 'n': 2}
    assert not os.path.exists(path + '.tmp')


def test_svo_modes_try_lossless_first():
    assert [m[0] for m in rr.SVO_MODES] == ['H265_LOSSLESS', 'H265']
    assert rr.SVO_MODES[0][1:] == (4, 0)
    assert rr.SVO_MODES[1][1:] == (2, 60000)
