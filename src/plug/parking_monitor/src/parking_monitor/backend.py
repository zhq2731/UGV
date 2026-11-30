"""ROS回调只处理数据，不在回调线程中操作界面。"""

from pathlib import Path
import threading
import time

from PyQt5 import QtCore

from .model import Config, MonitorModel, TOPICS
from .storage import SessionRecorder, read_bag


class Backend(QtCore.QObject):
    error = QtCore.pyqtSignal(str)
    loaded = QtCore.pyqtSignal(str)
    notice = QtCore.pyqtSignal(str)

    def __init__(self, output_dir, config=None, auto_record=True):
        super().__init__()
        self.lock = threading.RLock()
        self.model = MonitorModel(config)
        self.output_dir = Path(output_dir).expanduser()
        self.auto_record = auto_record
        self.auto_suppressed = False
        self.recorder = None
        self.last_folder = ''
        self.subscribers = []
        self.last_feedback = 0.
        self.live = self.connecting = self.loading = self.closed = False
        self.source_name = '等待连接'

    def connect_live(self):
        if self.connecting or self.loading or self.closed:
            return
        self.disconnect()
        with self.lock:
            self.model = MonitorModel(self.model.config)
            self.last_feedback = 0.
        self.live, self.connecting = True, True
        self.source_name = '连接 ROS 中'

        def worker():
            try:
                import rospy
                from driver_msgs.msg import ChassisReport, DriveCmd, SteeringWheelCmd
                from localization_msgs.msg import Localization
                from planning_msgs.msg import TrajectoryPointArray, OpenSpaceExecutionStatus
                from rosgraph_msgs.msg import Log
                from std_msgs.msg import Empty, Float64
                if not rospy.core.is_initialized():
                    rospy.init_node('parking_monitor', anonymous=True, disable_signals=True)
                types = [TrajectoryPointArray, Localization, ChassisReport, DriveCmd,
                         SteeringWheelCmd, Float64, Empty, Empty, OpenSpaceExecutionStatus, Log]
                if not self.live or self.closed:
                    return
                for topic, message_type in zip(TOPICS, types):
                    self.subscribers.append(rospy.Subscriber(
                        topic, message_type, lambda message, name=topic: self.receive(name, message),
                        queue_size=200))
                self.source_name = 'ROS 实时'
            except Exception as error:
                if not self.closed:
                    self.error.emit(str(error))
            finally:
                self.connecting = False
        threading.Thread(target=worker, daemon=True).start()

    def disconnect(self):
        self.live = False
        for subscriber in self.subscribers:
            subscriber.unregister()
        self.subscribers.clear()
        self.stop_recording('disconnect')

    def receive(self, topic, message):
        import rospy
        if not self.live or self.closed:
            return
        if topic == '/rosout_agg' and (
                message.name not in ['/trajectory_follower', '/planner'] or
                not any(value in message.msg for value in ['state ', 'LIOM '])):
            return
        try:
            received = rospy.get_time()
            with self.lock:
                new_task = topic == '/open_space_task_reset' or (
                    topic == '/trajectory' and (not self.model.active or self.model.is_finished(received)))
                if new_task:
                    self.auto_suppressed = False
                    if self.auto_record:
                        self.stop_recording('next_task')
                        self.model.clear_history(keep_current=False)
                row = self.model.consume(topic, message, received)
                if topic == '/chassis':
                    self.last_feedback = time.monotonic()
                if new_task and self.auto_record:
                    self.start_recording(skip_seed=topic)
                if self.recorder is not None:
                    self.recorder.message(topic, message, received)
                    if row is not None and (not self.auto_record or not self.model.is_finished(received)):
                        self.recorder.sample(row)
        except Exception as error:
            self.error.emit(str(error))

    def start_recording(self, skip_seed=None):
        import rospy
        with self.lock:
            if self.recorder is not None or not self.live:
                return
            if not self.model.active:
                self.model.begin_task(rospy.get_time())
            self.recorder = SessionRecorder(self.output_dir, self.model.config, self.model.task_id)
            self.last_folder = str(self.recorder.folder)
            # 保存开始记录时的上下文；不补写旧reset/goal消息，避免离线回放时
            # 人为创建额外任务。当前触发消息由receive统一写入一次。
            for topic in ['/trajectory', '/odomData', '/auto_chassis_drive_cmd',
                          '/auto_chassis_steeringwheel_cmd',
                          '/control/open_space_mpc/desired_tire_angle', '/chassis']:
                if topic == skip_seed or (topic == '/trajectory' and self.model.trajectory is None):
                    continue
                cached = self.model.latest_messages.get(topic)
                if cached is not None:
                    self.recorder.message(topic, cached[0], rospy.get_time())
            self.notice.emit('正在记录：'+self.last_folder)

    def stop_recording(self, reason='manual'):
        with self.lock:
            recorder, self.recorder = self.recorder, None
            if reason == 'manual':
                self.auto_suppressed = True
            if recorder is not None:
                try:
                    recorder.close(reason)
                    self.notice.emit('已保存：'+str(recorder.folder))
                except Exception as error:
                    self.error.emit(str(error))

    def poll(self):
        with self.lock:
            if self.recorder is not None:
                import rospy
                if self.recorder.error:
                    self.stop_recording('write_error')
                elif self.auto_record and self.model.is_finished(rospy.get_time()):
                    self.stop_recording('goal_reached')
            result = self.model.snapshot()
            result.update(recording=self.recorder is not None, live=self.live,
                          feedback_age=time.monotonic()-self.last_feedback if self.last_feedback else float('inf'),
                          source=self.source_name, folder=self.last_folder, loading=self.loading,
                          config=self.model.config)
            return result

    def open_bag(self, path):
        if self.loading:
            return
        self.disconnect()
        self.loading = True
        self.source_name = '正在读取记录'
        config = self.model.config

        def worker():
            try:
                model = read_bag(path, config, lambda percent: self.notice.emit('读取记录：%d%%' % percent))
                if self.closed:
                    return
                with self.lock:
                    self.model = model
                    self.source_name = '离线 · '+Path(path).name
                self.loaded.emit(str(path))
                self.notice.emit('已打开记录：'+str(path))
            except Exception as error:
                self.error.emit(str(error))
            finally:
                self.loading = False
        threading.Thread(target=worker, daemon=True).start()

    def close(self):
        self.closed = True
        self.disconnect()
        import rospy
        if rospy.core.is_initialized():
            rospy.signal_shutdown('parking monitor closed')
