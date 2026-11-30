"""与 Qt、ROS 运行环境解耦的数据计算，便于实录回放和数值验证。"""

from collections import deque
from dataclasses import dataclass
import hashlib
import math

import numpy as np

NAN = float('nan')
FIELDS = (
    'timestamp', 'time_s', 'task_id', 'trajectory_id', 'gear', 'x_m', 'y_m',
    'remaining_m', 'cross_track_m', 'plan_time_s', 'plan_velocity_mps',
    'target_velocity_mps', 'actual_velocity_mps', 'plan_acceleration_mps2',
    'target_acceleration_mps2', 'actual_acceleration_mps2', 'acceleration_timestamp',
    'plan_tire_deg', 'target_tire_deg', 'actual_tire_deg', 'command_throttle_pct',
    'command_brake_pct', 'actual_throttle_pct', 'actual_brake_pct',
    'pose_age_s', 'drive_age_s', 'steering_age_s', 'chassis_acceleration_field_mps2',
)
TOPICS = (
    '/trajectory', '/odomData', '/chassis', '/auto_chassis_drive_cmd',
    '/auto_chassis_steeringwheel_cmd', '/control/open_space_mpc/desired_tire_angle',
    '/open_space_task_reset', '/open_space_goal_reached',
    '/open_space_execution_status', '/rosout_agg',
)


def stamp(message, fallback):
    header = getattr(message, 'header', None)
    if header is None:
        header = getattr(getattr(message, 'location', None), 'header', None)
    value = header.stamp.to_sec() if header is not None else 0.
    return value if math.isfinite(value) and value > 0 else fallback


@dataclass
class Config:
    wheel_base: float = 4.0752487613
    steering_ratio: float = 1.0
    acceleration_window: float = .2
    stale_timeout: float = .5
    acceleration_source: str = 'speed_derivative'
    max_samples: int = 90000
    tail_seconds: float = 2.0


class AccelerationEstimator:
    def __init__(self, window):
        self.window = max(.06, window)
        self.values = deque()

    def reset(self):
        self.values.clear()

    def update(self, time, speed):
        if not (math.isfinite(time) and math.isfinite(speed)):
            self.reset()
            return NAN, NAN
        if self.values and (time < self.values[-1][0] or time-self.values[-1][0] > .5):
            self.reset()
        if not self.values or time > self.values[-1][0]:
            self.values.append((time, speed))
        while len(self.values) > 2 and self.values[0][0] < time-self.window:
            self.values.popleft()
        if len(self.values) < 3 or self.values[-1][0]-self.values[0][0] < .04:
            return NAN, NAN
        a = np.asarray(self.values)
        # 局部直线回归比逐帧差分抗噪。结果属于窗口中心，绘图时使用该时间，
        # 不把平滑窗口的半窗延迟误认为车辆控制延迟。
        center = float(a[:, 0].mean())
        dt = a[:, 0]-center
        slope = float(np.dot(dt, a[:, 1]-a[:, 1].mean()) / np.dot(dt, dt))
        return slope, center


class Trajectory:
    def __init__(self, message, identity, task, config):
        self.identity, self.task = identity, task
        self.direction = 1 if message.is_forward_shift else -1
        self.points = np.asarray([[p.x, p.y, p.v, p.a, p.kappa, p.relative_time]
                                  for p in message.points], dtype=float)
        if self.points.size == 0 or not np.isfinite(self.points).all():
            raise ValueError('轨迹为空或包含无效位置、速度、加速度、曲率、时间')
        self.lengths = np.linalg.norm(np.diff(self.points[:, :2], axis=0), axis=1)
        self.arc = np.r_[0., np.cumsum(self.lengths)]
        self.progress = 0
        self.config = config
        self.fingerprint = hashlib.sha256(self.points.tobytes()+bytes([self.direction > 0])).hexdigest()
        self.created_at = 0.

    def project(self, x, y):
        p = self.points
        if len(p) == 1 or not np.any(self.lengths > 1.e-6):
            index, ratio = len(p)-1, 0.
            point = p[index]
            remaining, distance = 0., float(np.linalg.norm(point[:2]-[x, y]))
            speed, accel, curvature, plan_time = point[2:]
        else:
            begin = max(0, self.progress-2)
            delta = p[begin+1:, :2]-p[begin:-1, :2]
            l2 = np.sum(delta*delta, axis=1)
            ratios = np.clip(np.divide(np.sum(([x, y]-p[begin:-1, :2])*delta, axis=1),
                                     l2, out=np.zeros_like(l2), where=l2 > 1.e-12), 0, 1)
            distances = np.linalg.norm(p[begin:-1, :2]+ratios[:, None]*delta-[x, y], axis=1)
            distances[l2 <= 1.e-12] = np.inf
            index = int(np.argmin(distances))+begin
            ratio = float(ratios[index-begin])
            if index < self.progress:
                index, ratio = self.progress, 0.
            self.progress = index
            left, right = p[index], p[index+1]
            speed = self.direction*math.sqrt(max(0., (1-ratio)*left[2]**2+ratio*right[2]**2))
            accel, curvature, plan_time = (1-ratio)*left[3:]+ratio*right[3:]
            remaining = float(self.arc[-1]-self.arc[index]-ratio*self.lengths[index])
            distance = float(np.linalg.norm(left[:2]+ratio*(right[:2]-left[:2])-[x, y]))
        # 本工程kappa按轨迹点排列方向定义，倒车转换成车头方向的前轮角。
        tire = math.degrees(math.atan(self.config.wheel_base*self.direction*curvature))
        return remaining, distance, plan_time, speed, accel, tire


class MonitorModel:
    def __init__(self, config=None):
        self.config = config or Config()
        self.estimator = AccelerationEstimator(self.config.acceleration_window)
        self.rows = deque(maxlen=self.config.max_samples)
        self.trajectories = []
        self.events = deque(maxlen=1000)
        self.latest_messages = {}
        self.trajectory = None
        self.task_id = self.trajectory_id = 0
        self.active = False
        self.finish_at = None
        self.first_stamp = None
        self.last_row = None
        self.last_direction = 1
        self.phase = '等待泊车任务'
        self.version = 0

    def begin_task(self, time):
        self.task_id += 1
        self.active = True
        self.finish_at = None
        self.trajectory = None
        if not self.rows:
            self.first_stamp = None
        self.estimator.reset()
        self.phase = '等待规划'
        self.events.append((time, self.task_id, 'task_start'))

    def clear_history(self, keep_current=True):
        self.rows.clear()
        self.trajectories = [] if self.trajectory is None or not keep_current else [self.trajectory]
        self.events.clear()
        self.first_stamp = None
        self.version += 1

    def is_finished(self, time):
        return self.finish_at is not None and time >= self.finish_at

    def consume(self, topic, message, received):
        """返回该底盘帧的同步样本；调用者负责外层锁和是否写入录制文件。"""
        if topic == '/rosout_agg':
            if message.name not in ['/trajectory_follower', '/planner']:
                return None
            if 'state ' in message.msg or 'LIOM ' in message.msg:
                self.events.append((received, self.task_id, message.msg))
                if 'state ' in message.msg:
                    self.phase = message.msg.split('->')[-1].strip()
            return None
        self.latest_messages[topic] = (message, stamp(message, received))
        if topic == '/open_space_task_reset':
            self.begin_task(received)
        elif topic == '/trajectory':
            if not self.active or self.is_finished(received):
                self.begin_task(received)
            candidate = Trajectory(message, self.trajectory_id+1, self.task_id, self.config)
            if self.trajectory is None or candidate.fingerprint != self.trajectory.fingerprint:
                self.trajectory_id += 1
                candidate.created_at = received
                self.trajectory = candidate
                self.trajectories.append(candidate)
                self.events.append((received, self.task_id, 'trajectory_'+str(self.trajectory_id)))
        elif topic == '/open_space_goal_reached':
            self.finish_at = received+self.config.tail_seconds
            self.phase = '目标到达 · 正在记录停车尾段'
        elif topic == '/open_space_execution_status':
            self.phase = '轨迹段末保持'
        elif topic == '/chassis':
            return self.sample(message, received)
        self.version += 1
        return None

    def fresh(self, topic, time):
        cached = self.latest_messages.get(topic)
        if cached is None:
            return None, NAN
        message, at = cached
        age = time-at
        # 回调顺序允许一个很小的未来时间偏差；超时信号以缺失值呈现，不能
        # 长时间沿用最后一个控制值冒充同步参考。
        return (message if -.05 <= age <= self.config.stale_timeout else None), age

    def sample(self, chassis, received):
        time = stamp(chassis, received)
        row = dict.fromkeys(FIELDS, NAN)
        if self.first_stamp is None:
            self.first_stamp = time
        direction = -1 if chassis.gear_location == 7 else (
            1 if 1 <= chassis.gear_location <= 6 else self.last_direction)
        if direction != self.last_direction:
            self.estimator.reset()
        self.last_direction = direction
        velocity = direction*abs(chassis.current_velocity)
        acceleration, accel_time = self.estimator.update(time, velocity)
        if self.config.acceleration_source == 'chassis':
            acceleration, accel_time = chassis.current_acceleration, time
        row.update(timestamp=time, time_s=time-self.first_stamp, task_id=self.task_id,
                   trajectory_id=self.trajectory_id, gear=chassis.gear_location,
                   actual_velocity_mps=velocity, actual_acceleration_mps2=acceleration,
                   acceleration_timestamp=accel_time, actual_tire_deg=chassis.front_wheel_angle,
                   actual_throttle_pct=chassis.throttle_pedal, actual_brake_pct=chassis.brake_pedal,
                   chassis_acceleration_field_mps2=chassis.current_acceleration)
        pose, row['pose_age_s'] = self.fresh('/odomData', time)
        if pose is not None and pose.is_valid:
            position = pose.location.pose.pose.position
            row.update(x_m=position.x, y_m=position.y)
            if self.trajectory is not None:
                keys = ('remaining_m', 'cross_track_m', 'plan_time_s', 'plan_velocity_mps',
                        'plan_acceleration_mps2', 'plan_tire_deg')
                row.update(zip(keys, self.trajectory.project(position.x, position.y)))
        drive, row['drive_age_s'] = self.fresh('/auto_chassis_drive_cmd', time)
        if drive is not None:
            row.update(target_velocity_mps=drive.velocity_target,
                       target_acceleration_mps2=drive.acc_target,
                       command_throttle_pct=drive.throttle_pedal, command_brake_pct=drive.brake_pedal)
        steer, row['steering_age_s'] = self.fresh('/control/open_space_mpc/desired_tire_angle', time)
        if steer is not None:
            row['target_tire_deg'] = math.degrees(steer.data)
        else:
            steer, row['steering_age_s'] = self.fresh('/auto_chassis_steeringwheel_cmd', time)
            if steer is not None:
                row['target_tire_deg'] = steer.steering_wheel_angle/self.config.steering_ratio
        self.last_row = row
        if self.active and not self.is_finished(received):
            self.rows.append(row)
        elif self.is_finished(received):
            self.active = False
            self.phase = '泊车完成'
        self.version += 1
        return row

    def snapshot(self):
        return dict(rows=list(self.rows), trajectories=list(self.trajectories),
                    events=list(self.events), last_row=self.last_row, phase=self.phase,
                    active=self.active, task_id=self.task_id, version=self.version)
