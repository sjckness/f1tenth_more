"""raw_recorder_node: one rosbag2 + one ZED SVO2 per session (the raw_recorder component).

A session starts when the node starts and ends when it stops: with the
stack (car-stack stop), or with a restart of the component, which closes the
session and opens a new one. The preset (config/raw_recorder_presets.yaml)
says which topics go into the bag and whether the ZED records its SVO2.
Layout and manifest: f1tenth_logger/raw_recorder.py.

    ros2 launch f1tenth_logger raw_recorder.launch.py preset:=hydra

Under the supervisor: enable_raw_recorder:=true (or a profile that sets it,
teleop_hydra), and component_args raw_recorder: {preset: ..., svo: ...}.

THE SVO. The ZED wrapper writes it itself (zed_msgs/srv/StartSvoRec on
<zed_node>/start_svo_rec, std_srvs/Trigger on <zed_node>/stop_svo_rec): the
raw stereo pair at the grab resolution (HD720 30 fps) with the camera IMU,
encoded on the Jetson's NVENC, so it costs the CPU almost nothing. The node
waits for the service up to svo_wait_sec (the camera opens after the stack
starts), tries H265_LOSSLESS and falls back to H265 at 60000 kbit/s (the
order of tools/zed_svo.py). A recording left open by a previous session
("already enabled") is stopped first. Replayed offline by the wrapper
(svo_path:=<file>, use_svo_timestamps), the SVO gives back every camera topic
at any depth mode, on the timestamps the bag's TF and odometry carry.

SIGNALS. rclpy is initialised WITHOUT its own signal handlers and main()
installs SIGINT/SIGTERM handlers that only set a flag. The stop sequence
needs a live rclpy context (stop_svo_rec is a service call), and rclpy's own
SIGINT handler would have shut the context down first. The bag uses
rosbag2_py's Recorder(storage_options, record_options) with
start_spin()/record()/stop(): measured on linus with rosbag2 0.26.11 (the
version in the car image), SIGINT then reaches this node's handler and stop()
writes metadata.yaml. The deprecated Recorder() + record(so, ro) on a thread,
mission_logger_node's pattern, died with SIGSEGV on SIGINT in the same test.

TIME BUDGET AT STOP. The supervisor SIGKILLs a component 10 s after the
SIGINT of a restart (restart_timeout_sec) and 5 s after the one of a full
stack stop; ros2 launch sends SIGTERM after sigterm_timeout. Stopping the SVO
and flushing the bag's 100 MiB cache takes well under that. A bag killed
anyway keeps its mcap data without metadata.yaml: `ros2 bag reindex <bag>`.

DISK. The hydra preset writes ~1.5 GB/min of bag (bgra8 + 32FC1 at the
camera's delivered rate) and the SVO up to ~1.7 GB/min (H265_LOSSLESS). The
node refuses to start a session below min_free_gb and ends the running one
when free space falls below it. Either way it stays alive and idle, so the
supervisor's watchdog does not respawn it into a new session.

STATUS. /raw_recorder/status (std_msgs/String, JSON, latched, 1 Hz): state,
session, elapsed, bag and SVO bytes, SVO mode, free GB. A progress line goes
to the log every progress_log_sec.

ROS_SUPER_CLIENT=TRUE comes from the launch file: under the Discovery Server a
plain client never learns the other participants' topics, and the bag stays
empty (mission_logger.launch.py, Phase 5).
"""

import datetime
import json
import os
import signal
import socket
import threading
import time

from ament_index_python.packages import get_package_share_directory
from f1tenth_logger import raw_recorder as rr
from f1tenth_params.stack_provenance import read_image_provenance, stack_launch_cmd
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
import rosbag2_py
from std_msgs.msg import String
from std_srvs.srv import Trigger

_STACK_ARGS_FILE = os.path.expanduser('~/.config/f1tenth_car/stack_args')
_BAG_NODE_NAME = 'raw_recorder_bag'
_SVO_STOP_TIMEOUT_S = 3.0


def _gb(value):
    return '?' if value is None else f'{value:.0f}'


def _best_effort_qos(depth):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)


def _reliable_deep_qos(depth):
    # RELIABLE + deep queue, never for /tf_static (TRANSIENT_LOCAL, left to
    # rosbag2's own adaptation): mission_logger_node._reliable_deep_qos.
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)


class RawRecorderNode(Node):

    def __init__(self):
        super().__init__('raw_recorder_node')
        p = self.declare_parameter

        def number(name, default):
            # Accept 20 as well as 20.0 (a hand-written --ros-args or profile value).
            return float(self.declare_parameter(
                name, default, ParameterDescriptor(dynamic_typing=True)).value)

        self.preset_name = str(p('preset', 'hydra').value)
        presets_file = str(p('presets_file', '').value) or os.path.join(
            get_package_share_directory('f1tenth_logger'), 'config', rr.PRESETS_FILE)
        self.root = os.path.expanduser(str(p('root_dir', '~/f1tenth_archive/raw').value))
        storage_id = str(p('storage_id', 'mcap').value)
        self.svo_wanted = bool(p('svo', True).value)
        self.zed_node = '/' + str(p('zed_node', '/zed2/zed_node').value).strip('/')
        self.svo_wait_sec = number('svo_wait_sec', 120.0)
        self.min_free_gb = number('min_free_gb', 20.0)
        self.split_gb = number('split_gb', 4.0)
        self.qos_depth = int(p('qos_depth', 100).value)
        self.deep_queue_depth = int(p('deep_queue_depth', 1000).value)
        self.progress_log_sec = number('progress_log_sec', 30.0)
        disk_check_sec = number('disk_check_sec', 5.0)

        presets = rr.load_presets(presets_file)
        if self.preset_name not in presets:
            raise rr.PresetError(f'preset {self.preset_name!r} not in {presets_file} '
                                 f'(known: {sorted(presets)})')
        self.preset = presets[self.preset_name]
        self.svo_enabled = self.svo_wanted and self.preset['svo']
        self.storage_id = self._resolve_storage_id(storage_id)

        self.state = 'idle'
        self.recorder = None
        self.session_dir = None
        self.manifest = None
        self.t0 = None
        self.free = None
        self._ended = False
        self._last_progress = time.monotonic()
        self.svo = {'enabled': self.svo_enabled, 'state': 'off' if not self.svo_enabled
                    else 'waiting', 'mode': None, 'path': None, 'error': None,
                    'attempts': []}
        self._svo_attempt = 0
        self._svo_pending = False
        self._svo_cleared = False

        self.status_pub = self.create_publisher(
            String, '/raw_recorder/status',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

        os.makedirs(self.root, exist_ok=True)
        self.free = rr.free_gb(self.root)
        if rr.low_disk(self.free, self.min_free_gb):
            self.state = 'refused_low_disk'
            self.svo['state'] = 'off'
            self.get_logger().error(
                f'NOT RECORDING: {self.free:.1f} GB free in {self.root}, below min_free_gb '
                f'{self.min_free_gb:g}. Free space, then restart the raw_recorder component.')
        else:
            self._start_session()

        self.create_timer(1.0, self._publish_status)
        if self.state == 'recording':
            self.create_timer(disk_check_sec, self._check_disk)
            if self.svo_enabled:
                self._svo_start_client = None
                self._svo_stop_client = self.create_client(
                    Trigger, f'{self.zed_node}/stop_svo_rec')
                self._svo_timer = self.create_timer(1.0, self._svo_tick)

    # ---- session -------------------------------------------------------------------------------

    def _resolve_storage_id(self, wanted):
        try:
            available = set(rosbag2_py.get_registered_writers())
        except Exception:  # noqa: BLE001 - an old rosbag2_py: trust the request
            return wanted
        if wanted in available:
            return wanted
        fallback = 'sqlite3' if 'sqlite3' in available else sorted(available)[0]
        self.get_logger().warn(f'storage_id {wanted!r} not registered '
                               f'(available: {sorted(available)}): using {fallback!r}')
        return fallback

    def _start_session(self):
        name = rr.session_name(datetime.datetime.now(), self.preset_name)
        self.session_dir = rr.new_session_dir(self.root, name)
        name = os.path.basename(self.session_dir)
        bag_dir = os.path.join(self.session_dir, 'bag')
        if self.svo_enabled:
            self.svo['path'] = os.path.join(self.session_dir, f'{name}.svo2')
        self.t0 = time.monotonic()
        self.manifest = {
            'session': name,
            'preset': self.preset_name,
            'description': self.preset['description'],
            'topics': self.preset['topics'],
            'best_effort_topics': self.preset['best_effort_topics'],
            'deep_queue_topics': self.preset['deep_queue_topics'],
            'storage_id': self.storage_id,
            'split_gb': self.split_gb,
            'bag_dir': bag_dir,
            'start_time': rr.utc_now_iso(),
            'end_time': None,
            'state': 'recording',
            'stop_reason': None,
            'free_gb_at_start': None if self.free is None else round(self.free, 1),
            'min_free_gb': self.min_free_gb,
            'host': socket.gethostname(),
            'image': os.environ.get('F1TENTH_IMAGE_REF'),
            'git': read_image_provenance(os.environ.get('F1TENTH_IMAGE_SOURCES'),
                                         os.environ.get('F1TENTH_CAR_SYNC')),
            'stack_args': rr.read_text(_STACK_ARGS_FILE),
            'stack_launch_cmd': stack_launch_cmd(),
            'svo': dict(self.svo),
            'bag_bytes': 0,
            'svo_bytes': 0,
        }
        try:
            self.recorder = self._open_bag(bag_dir)
        except Exception as exc:  # noqa: BLE001
            self.state = 'recorder_failed'
            self.manifest.update(state=self.state, stop_reason=f'bag: {exc}',
                                 end_time=rr.utc_now_iso())
            self._write_manifest()
            self.get_logger().error(f'NOT RECORDING: the bag did not open ({exc})')
            return
        self.state = 'recording'
        self._write_manifest()
        self.get_logger().info(
            f'session {name}: preset {self.preset_name}, {len(self.preset["topics"])} topics '
            f'-> {bag_dir} ({self.storage_id}); SVO '
            f'{"waiting for " + self.zed_node if self.svo_enabled else "off"}; '
            f'{_gb(self.free)} GB free, floor {self.min_free_gb:g} GB')

    def _open_bag(self, bag_dir):
        # max_cache_size explicitly: rosbag2_py's default is 0, `ros2 bag record`'s
        # 100 MiB (mission_logger_node). rosbag2 creates bag_dir itself.
        storage = rosbag2_py.StorageOptions(
            uri=bag_dir, storage_id=self.storage_id, max_cache_size=100 * 1024 * 1024,
            max_bagfile_size=int(self.split_gb * 1e9) if self.split_gb > 0 else 0)
        record = rosbag2_py.RecordOptions()
        record.all_topics = False
        record.topics = list(self.preset['topics'])
        record.is_discovery_disabled = False
        record.rmw_serialization_format = 'cdr'
        record.topic_polling_interval = datetime.timedelta(milliseconds=100)
        overrides = {t: _best_effort_qos(self.qos_depth)
                     for t in self.preset['best_effort_topics']}
        overrides.update({t: _reliable_deep_qos(self.deep_queue_depth)
                          for t in self.preset['deep_queue_topics']})
        record.topic_qos_profile_overrides = overrides
        recorder = rosbag2_py.Recorder(storage, record, node_name=_BAG_NODE_NAME)
        recorder.start_spin()
        recorder.record()
        return recorder

    def end_session(self, state, reason, executor=None):
        """Stop the SVO and the bag, rewrite the manifest. Idempotent.

        With an executor (main thread, at shutdown) the SVO stop is waited for;
        from a callback (low disk) it is only sent.
        """
        if self._ended or self.state != 'recording':
            return
        self._ended = True
        if self.svo['state'] == 'recording':
            self._stop_svo(executor)
        if self.recorder is not None:
            try:
                self.recorder.stop()
                self.recorder.stop_spin()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f'bag stop failed: {exc}')
        self.state = state
        self.manifest.update(state=state, stop_reason=reason, end_time=rr.utc_now_iso())
        self._update_sizes()
        self._write_manifest()
        self._publish_status()
        self.get_logger().info(
            f'session {self.manifest["session"]} {state} ({reason}): '
            f'{self._elapsed() / 60.0:.1f} min, bag {self.manifest["bag_bytes"] / 1e9:.2f} GB, '
            f'SVO {self.manifest["svo_bytes"] / 1e9:.2f} GB -> {self.session_dir}')

    # ---- SVO -----------------------------------------------------------------------------------

    def _svo_tick(self):
        if self._ended or self._svo_pending or self.svo['state'] != 'waiting':
            return
        if self._elapsed() > self.svo_wait_sec:
            self._svo_failed(f'{self.zed_node}/start_svo_rec not available after '
                             f'{self.svo_wait_sec:g} s')
            return
        if self._svo_start_client is None:
            try:
                from zed_msgs.srv import StartSvoRec
            except ImportError as exc:
                self._svo_failed(f'zed_msgs not installed ({exc})')
                return
            self._svo_type = StartSvoRec
            self._svo_start_client = self.create_client(
                StartSvoRec, f'{self.zed_node}/start_svo_rec')
        if not self._svo_start_client.service_is_ready():
            return
        name, mode, bitrate = rr.SVO_MODES[self._svo_attempt]
        req = self._svo_type.Request(bitrate=bitrate, compression_mode=mode,
                                     target_framerate=0, input_transcode=False,
                                     svo_filename=self.svo['path'])
        self._svo_pending = True
        self._svo_start_client.call_async(req).add_done_callback(
            lambda fut, n=name, b=bitrate: self._svo_answer(fut, n, b))

    def _svo_answer(self, future, name, bitrate):
        self._svo_pending = False
        try:
            res = future.result()
        except Exception as exc:  # noqa: BLE001
            res, err = None, str(exc)
        else:
            err = None if res is None else res.message
        self.svo['attempts'].append({'mode': name, 'ok': bool(res and res.success),
                                     'message': err})
        if res is not None and res.success:
            if self._ended:
                # The session ended while the request was in flight.
                self.svo['state'] = 'recording'
                self._stop_svo(None)
                return
            self.svo.update(state='recording', mode=name, bitrate=bitrate)
            self.manifest['svo'] = dict(self.svo)
            self._write_manifest()
            self.get_logger().info(f'SVO recording: {name} '
                                   f'bitrate={bitrate or "default"} -> {self.svo["path"]}')
            return
        if res is not None and 'already' in (res.message or '').lower() \
                and not self._svo_cleared:
            # A recording a previous session left open: stop it, then retry.
            self._svo_cleared = True
            self.get_logger().warn('the ZED was already recording an SVO (a previous '
                                   'session?): stopping it and retrying')
            self._svo_pending = True
            self._svo_stop_client.call_async(Trigger.Request()).add_done_callback(
                lambda _f: setattr(self, '_svo_pending', False))
            return
        self.get_logger().warn(f'SVO {name} refused: {err}')
        self._svo_attempt += 1
        if self._svo_attempt >= len(rr.SVO_MODES):
            self._svo_failed(f'every mode refused, last: {err}')

    def _svo_failed(self, why):
        self.svo.update(state='failed', error=why)
        if self.manifest is not None:
            self.manifest['svo'] = dict(self.svo)
            self._write_manifest()
        self.get_logger().error(f'NO SVO in this session: {why}. The bag keeps recording.')

    def _stop_svo(self, executor):
        future = self._svo_stop_client.call_async(Trigger.Request())
        if executor is None:
            self.svo['state'] = 'stop_sent'
            return
        executor.spin_until_future_complete(future, timeout_sec=_SVO_STOP_TIMEOUT_S)
        res = future.result() if future.done() else None
        if res is not None and res.success:
            self.svo['state'] = 'stopped'
        else:
            # The ZED closes the file itself when it shuts down with the stack.
            self.svo.update(state='stop_unconfirmed',
                            error=(res.message if res is not None else
                                   f'no answer in {_SVO_STOP_TIMEOUT_S:g} s'))
            self.get_logger().warn(f'stop_svo_rec not confirmed: {self.svo["error"]}')

    # ---- timers --------------------------------------------------------------------------------

    def _check_disk(self):
        if self.state != 'recording':
            return
        self.free = rr.free_gb(self.root)
        if rr.low_disk(self.free, self.min_free_gb):
            self.get_logger().error(
                f'{self.free:.1f} GB free, below min_free_gb {self.min_free_gb:g}: '
                'ending the session to protect the disk')
            self.end_session('stopped_low_disk', f'free {self.free:.1f} GB')
            return
        self._update_sizes()
        if time.monotonic() - self._last_progress >= self.progress_log_sec:
            self._last_progress = time.monotonic()
            self._write_manifest()
            self.get_logger().info(
                f'recording {self._elapsed() / 60.0:.1f} min: bag '
                f'{self.manifest["bag_bytes"] / 1e9:.2f} GB, SVO '
                f'{self.manifest["svo_bytes"] / 1e9:.2f} GB ({self.svo["state"]}), '
                f'{_gb(self.free)} GB free')

    def _publish_status(self):
        status = {'state': self.state, 'preset': self.preset_name,
                  'free_gb': None if self.free is None else round(self.free, 1),
                  'svo': {k: self.svo[k] for k in ('state', 'mode', 'error')}}
        if self.manifest is not None:
            status.update(session=self.manifest['session'], dir=self.session_dir,
                          elapsed_s=round(self._elapsed(), 1),
                          bag_bytes=self.manifest.get('bag_bytes'),
                          svo_bytes=self.manifest.get('svo_bytes'))
        self.status_pub.publish(String(data=json.dumps(status, sort_keys=True)))

    # ---- helpers -------------------------------------------------------------------------------

    def _elapsed(self):
        return 0.0 if self.t0 is None else time.monotonic() - self.t0

    def _update_sizes(self):
        if self.manifest is None:
            return
        self.manifest['bag_bytes'] = rr.tree_bytes(self.manifest['bag_dir'])
        self.manifest['svo_bytes'] = rr.tree_bytes(self.svo['path']) if self.svo['path'] else 0
        self.manifest['duration_s'] = round(self._elapsed(), 1)
        self.manifest['svo'] = dict(self.svo)

    def _write_manifest(self):
        if self.manifest is None or self.session_dir is None:
            return
        try:
            rr.write_json_atomic(os.path.join(self.session_dir, 'manifest.json'), self.manifest)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'could not write the manifest: {exc}')


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = threading.Event()

    def _on_signal(_signum, _frame):
        stop.set()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)
    node = None
    try:
        node = RawRecorderNode()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        while not stop.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.2)
        node.end_session('complete', 'stopped', executor)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
