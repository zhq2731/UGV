"""后台写入原始消息与同步CSV；离线导入不向ROS发布任何消息。"""

from dataclasses import asdict
from datetime import datetime
import csv
import json
from pathlib import Path
from queue import Queue
from threading import Thread
import time

from .model import FIELDS, TOPICS, MonitorModel


def write_trajectories(path, trajectories):
    with Path(path).open('w', newline='', encoding='utf-8') as handle:
        writer = csv.writer(handle)
        writer.writerow(['task_id', 'trajectory_id', 'point', 'x_m', 'y_m',
                         'velocity_mps', 'acceleration_mps2', 'kappa_per_m', 'relative_time_s'])
        for trajectory in trajectories:
            for index, point in enumerate(trajectory.points):
                writer.writerow([trajectory.task, trajectory.identity, index]+point.tolist())


def export_csv(path, rows, trajectories, config):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', newline='', encoding='utf-8') as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    write_trajectories(path.with_suffix('.trajectory.csv'), trajectories)
    path.with_suffix('.meta.json').write_text(json.dumps({
        'config': asdict(config), 'samples': len(rows),
        'acceleration_source': config.acceleration_source,
        'time_base': 'ROS message header stamp, fallback to bag/receive ROS time',
        'planned_reference': 'trajectory interpolated at vehicle projection, without preview',
        'actual_acceleration_time': 'window center for speed derivative; no control delay alignment',
        'actual_tire_angle': 'equivalent front tire angle in degrees',
    }, ensure_ascii=False, indent=2), encoding='utf-8')


class SessionRecorder:
    def __init__(self, output_dir, config, task_id):
        base = Path(output_dir).expanduser()
        base.mkdir(parents=True, exist_ok=True)
        self.folder = base/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.folder.mkdir()
        self.config, self.task_id = config, task_id
        self.queue = Queue()
        self.error = ''
        self.samples = self.messages = 0
        self.reason = ''
        self.closed = False
        self.thread = Thread(target=self.run, daemon=True)
        self.thread.start()

    def message(self, topic, message, time):
        if not self.closed and not self.error:
            self.queue.put(('message', topic, message, time))

    def sample(self, row):
        if not self.closed and not self.error:
            self.queue.put(('sample', row))

    def close(self, reason):
        if not self.closed:
            self.closed, self.reason = True, reason
            self.queue.put(None)
        self.thread.join(timeout=10.)
        if self.thread.is_alive():
            raise RuntimeError('记录仍在后台保存，请保持窗口开启')
        if self.error:
            raise RuntimeError(self.error)

    def run(self):
        import rosbag
        import rospy
        bag = csv_handle = None
        trajectories = {}
        try:
            bag = rosbag.Bag(str(self.folder/'raw.bag.active'), 'w')
            csv_handle = (self.folder/'samples.csv').open('w', newline='', encoding='utf-8')
            writer = csv.DictWriter(csv_handle, fieldnames=FIELDS)
            writer.writeheader()
            flush_at = time.monotonic()
            while True:
                item = self.queue.get()
                if item is None:
                    break
                if item[0] == 'sample':
                    writer.writerow(item[1])
                    self.samples += 1
                else:
                    _, topic, message, at = item
                    bag.write(topic, message, rospy.Time.from_sec(at))
                    self.messages += 1
                    if topic == '/trajectory':
                        key = (message.is_forward_shift, tuple(
                            (p.x, p.y, p.v, p.a, p.kappa, p.relative_time) for p in message.points))
                        trajectories[key] = message
                if time.monotonic()-flush_at > 1.:
                    csv_handle.flush()
                    flush_at = time.monotonic()
        except Exception as error:
            self.error = str(error)
        finally:
            if csv_handle is not None:
                csv_handle.close()
            if bag is not None:
                try:
                    bag.close()
                    if not self.error:
                        (self.folder/'raw.bag.active').rename(self.folder/'raw.bag')
                except Exception as error:
                    self.error = str(error)
            try:
                # 原始轨迹单独保存，便于不依赖ROS的后处理。
                with (self.folder/'trajectories.csv').open('w', newline='', encoding='utf-8') as handle:
                    writer = csv.writer(handle)
                    writer.writerow(['trajectory', 'point', 'forward', 'x_m', 'y_m',
                                     'v_mps', 'a_mps2', 'kappa', 'relative_time_s'])
                    for index, message in enumerate(trajectories.values(), 1):
                        for j, p in enumerate(message.points):
                            writer.writerow([index, j, message.is_forward_shift, p.x, p.y,
                                             p.v, p.a, p.kappa, p.relative_time])
                (self.folder/'metadata.json').write_text(json.dumps({
                    'config': asdict(self.config), 'task_id': self.task_id,
                    'samples': self.samples, 'raw_messages': self.messages,
                    'complete': not bool(self.error), 'error': self.error,
                    'finish_reason': self.reason,
                    'acceleration_source': self.config.acceleration_source,
                    'time_base': 'ROS time; actual acceleration is estimated by default',
                }, ensure_ascii=False, indent=2), encoding='utf-8')
            except Exception as error:
                self.error = str(error)


def read_bag(path, config, progress=None):
    import rosbag
    model = MonitorModel(config)
    with rosbag.Bag(str(path)) as bag:
        count = bag.get_message_count(topic_filters=list(TOPICS))
        for index, (topic, message, at) in enumerate(bag.read_messages(topics=list(TOPICS))):
            model.consume(topic, message, at.to_sec())
            if progress is not None and index % 2000 == 0:
                progress(int(100*index/max(1, count)))
    return model
