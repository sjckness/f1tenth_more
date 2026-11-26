"""Raw recorder: presets, session layout, disk guard (pure, no ROS).

raw_recorder_node records one SESSION from its start to its stop: a rosbag2
of a preset's topics and, when the preset asks for it, the ZED's own SVO2.
Unlike mission_logger_node it does not follow /mission/status: it is for
manual driving (the teleop_hydra profile), where there is no mission.

Session layout, under root_dir (default ~/f1tenth_archive/raw, outside the
mission archive's complete/, so f1tenth-archive.service never rsyncs GBs of
images over Wi-Fi)::

    <root>/<YYYY-mm-ddTHH-MM-SS>_<preset>/
        bag/                      rosbag2 (mcap), split every split_gb
        <session>.svo2            the ZED SVO2 (raw stereo + IMU), if enabled
        manifest.json             written at start, rewritten at every state change

The manifest's ``state``: recording -> complete | stopped_low_disk |
recorder_failed; refused_low_disk when the session never started.
"""

import datetime
import json
import os
import re
import shutil

import yaml

PRESETS_FILE = 'raw_recorder_presets.yaml'

# The SVO compression modes tried in order (zed_msgs/srv/StartSvoRec
# compression_mode as zed_camera_component_main.cpp maps it: 4 H265_LOSSLESS,
# 2 H265). The same order as tools/zed_svo.py: lossless first, then H265 at
# the 60000 kbit/s maximum if the encoder refuses lossless.
SVO_MODES = (('H265_LOSSLESS', 4, 0), ('H265', 2, 60000))

_TOPIC_RE = re.compile(r'^/[A-Za-z0-9_/]+$')
_PRESET_RE = re.compile(r'^[A-Za-z0-9_-]+$')


class PresetError(ValueError):
    """A preset file or preset that is missing or malformed."""


def load_presets(path):
    """Return {name: preset} from a presets YAML file, validated.

    A preset is {'description': str, 'svo': bool, 'topics': [str],
    'best_effort_topics': [str], 'deep_queue_topics': [str]}.
    """
    try:
        with open(path) as fh:
            data = yaml.safe_load(fh) or {}
    except OSError as exc:
        raise PresetError(f'cannot read {path}: {exc}') from exc
    except yaml.YAMLError as exc:
        raise PresetError(f'{path} is not valid YAML: {exc}') from exc
    raw = data.get('presets') if isinstance(data, dict) else None
    if not isinstance(raw, dict) or not raw:
        raise PresetError(f'{path}: a non-empty "presets" mapping is expected')
    return {str(name): _validate(str(name), body) for name, body in raw.items()}


def _topic_list(name, key, value):
    if value is None:
        return []
    if not isinstance(value, list) or not all(isinstance(t, str) for t in value):
        raise PresetError(f'preset {name!r}: {key} must be a list of topic names')
    bad = [t for t in value if not _TOPIC_RE.match(t)]
    if bad:
        raise PresetError(f'preset {name!r}: {key} has invalid topic names {bad}')
    if len(set(value)) != len(value):
        raise PresetError(f'preset {name!r}: {key} lists a topic twice')
    return list(value)


def _validate(name, body):
    if not _PRESET_RE.match(name):
        raise PresetError(f'preset name {name!r}: letters, digits, _ and - only')
    if not isinstance(body, dict):
        raise PresetError(f'preset {name!r} must be a mapping')
    unknown = sorted(set(body) - {'description', 'svo', 'topics', 'best_effort_topics',
                                  'deep_queue_topics'})
    if unknown:
        raise PresetError(f'preset {name!r}: unknown keys {unknown}')
    topics = _topic_list(name, 'topics', body.get('topics'))
    if not topics:
        raise PresetError(f'preset {name!r}: topics is empty')
    best_effort = _topic_list(name, 'best_effort_topics', body.get('best_effort_topics'))
    deep = _topic_list(name, 'deep_queue_topics', body.get('deep_queue_topics'))
    for key, sub in (('best_effort_topics', best_effort), ('deep_queue_topics', deep)):
        missing = sorted(set(sub) - set(topics))
        if missing:
            raise PresetError(f'preset {name!r}: {key} not in topics: {missing}')
    both = sorted(set(best_effort) & set(deep))
    if both:
        raise PresetError(f'preset {name!r}: both best effort and deep queue: {both}')
    svo = body.get('svo', False)
    if not isinstance(svo, bool):
        raise PresetError(f'preset {name!r}: svo must be true or false')
    return {'description': str(body.get('description') or '').strip(), 'svo': svo,
            'topics': topics, 'best_effort_topics': best_effort, 'deep_queue_topics': deep}


def session_name(now, preset):
    """``<YYYY-mm-ddTHH-MM-SS>_<preset>``, local time like ~/raw_data clips."""
    return f'{now:%Y-%m-%dT%H-%M-%S}_{preset}'


def new_session_dir(root, name):
    """Create and return a fresh session directory under root (``-2``, ``-3`` on a clash)."""
    os.makedirs(root, exist_ok=True)
    for n in range(1, 100):
        path = os.path.join(root, name if n == 1 else f'{name}-{n}')
        try:
            os.mkdir(path)
            return path
        except FileExistsError:
            continue
    raise RuntimeError(f'no free session directory for {name} under {root}')


def free_gb(path):
    """Free space (GB, 1e9 bytes) of the filesystem holding path, or None."""
    try:
        return shutil.disk_usage(path).free / 1e9
    except OSError:
        return None


def low_disk(free, min_free_gb):
    """Tell whether the free space is known and below the floor."""
    return free is not None and free < float(min_free_gb)


def tree_bytes(path):
    """Total size of the regular files under path (0 if it does not exist)."""
    total = 0
    if os.path.isfile(path):
        return os.path.getsize(path)
    for dirpath, _dirs, files in os.walk(path):
        for f in files:
            try:
                total += os.path.getsize(os.path.join(dirpath, f))
            except OSError:
                pass
    return total


def utc_now_iso():
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def write_json_atomic(path, payload):
    """Write JSON through a temp file and a rename: never a half-written manifest."""
    tmp = f'{path}.tmp'
    with open(tmp, 'w') as fh:
        json.dump(payload, fh, indent=2, sort_keys=True)
    os.replace(tmp, path)


def read_text(path, limit=4096):
    """Return the stripped content of a small text file, or None."""
    try:
        with open(path) as fh:
            return fh.read(limit).strip()
    except OSError:
        return None
