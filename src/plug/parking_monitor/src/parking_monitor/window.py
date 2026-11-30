"""独立Qt桌面界面：四图对比、任务录制、记录回看。"""

from datetime import datetime
import math
from pathlib import Path

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets
from matplotlib import rcParams
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg, NavigationToolbar2QT
from matplotlib.figure import Figure

from .storage import export_csv


COLORS = dict(plan='#7280D9', target='#D98A32', actual='#099C8B')
PHASES = dict(IDLE='等待任务', HOLD_STOP='停车准备', SHIFT_GEAR='换挡确认',
              PREPARE_STEERING='转角准备', EXECUTING='轨迹跟踪',
              SEGMENT_END_HOLD='段末保持', STRAIGHTEN_STEERING='回正前轮',
              COMPLETE='泊车完成', GOAL_REACHED='目标到达',
              TRACKING_COMMITTED_SEGMENT='执行泊车轨迹', PLANNING='规划中',
              WAITING_FOR_INPUT='等待规划输入', STOP_AT_CUSP='换向停车')


def number(value, precision=2):
    return ('%.*f' % (precision, value)) if value is not None and math.isfinite(value) else '—'


class Dashboard(QtWidgets.QMainWindow):
    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        self.setWindowTitle('泊车过程监控 · Open Space Planner')
        self.resize(1460, 990)
        self.last_version = None
        self.task_ids = []
        self.playing = False
        self.offline_rows = []
        self._force_redraw = True
        rcParams.update({'font.family': 'sans-serif',
                         'font.sans-serif': ['Noto Sans CJK JP', 'DejaVu Sans'],
                         'axes.unicode_minus': False, 'font.size': 9})
        self.setStyleSheet('''
            QMainWindow,QWidget { background:#F3F6FA; color:#23354D; font-size:13px; }
            QFrame#card { background:white; border:1px solid #DFE6EF; border-radius:9px; }
            QFrame#card QLabel { background:transparent; }
            QPushButton { background:white; border:1px solid #CCD7E5; border-radius:6px;
                          padding:7px 12px; min-height:20px; }
            QPushButton:hover { background:#EAF0F8; }
            QPushButton:disabled { color:#9BA9B8; border-color:#DFE6EE; }
            QPushButton#record { background:#107F72; color:white; border:0; }
            QPushButton#record:checked { background:#BC4A49; }
            QPushButton#record:disabled { background:#AFBFCC; color:white; }
            QComboBox { background:white; border:1px solid #CCD7E5; border-radius:5px; padding:5px; }
            QCheckBox { spacing:6px; }
            QStatusBar { background:#EAF0F6; }
        ''')
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        layout = QtWidgets.QVBoxLayout(central)
        layout.setContentsMargins(20, 14, 20, 8)
        layout.setSpacing(10)
        header = QtWidgets.QHBoxLayout()
        title = QtWidgets.QLabel('泊车过程监控')
        title.setStyleSheet('font-size:23px; font-weight:600; color:#162C45;')
        header.addWidget(title)
        subtitle = QtWidgets.QLabel('规划轨迹  /  控制目标  /  车辆反馈')
        subtitle.setStyleSheet('color:#73839A; margin-left:12px;')
        header.addWidget(subtitle)
        header.addStretch()
        self.connection = QtWidgets.QLabel('● 等待数据')
        self.connection.setStyleSheet('color:#8B97A8;')
        header.addWidget(self.connection)
        layout.addLayout(header)

        controls = QtWidgets.QHBoxLayout()
        self.auto = QtWidgets.QCheckBox('任务自动记录')
        self.auto.setChecked(backend.auto_record)
        self.auto.toggled.connect(lambda value: setattr(backend, 'auto_record', value))
        controls.addWidget(self.auto)
        self.record_button = QtWidgets.QPushButton('开始新记录')
        self.record_button.setObjectName('record')
        self.record_button.setCheckable(True)
        self.record_button.clicked.connect(self.toggle_record)
        controls.addWidget(self.record_button)
        self.live_button = QtWidgets.QPushButton('连接实时')
        self.live_button.clicked.connect(self.connect_live)
        controls.addWidget(self.live_button)
        self.open_button = QtWidgets.QPushButton('打开记录')
        self.open_button.clicked.connect(self.open_bag)
        controls.addWidget(self.open_button)
        self.export_button = QtWidgets.QPushButton('导出 CSV')
        self.export_button.clicked.connect(self.export)
        controls.addWidget(self.export_button)
        screenshot = QtWidgets.QPushButton('保存曲线图')
        screenshot.clicked.connect(self.save_plot)
        controls.addWidget(screenshot)
        folder = QtWidgets.QPushButton('记录目录')
        folder.clicked.connect(self.choose_folder)
        controls.addWidget(folder)
        controls.addStretch()
        controls.addWidget(QtWidgets.QLabel('任务'))
        self.task = QtWidgets.QComboBox()
        self.task.addItem('全部任务', -1)
        self.task.currentIndexChanged.connect(self.task_changed)
        controls.addWidget(self.task)
        self.range = QtWidgets.QComboBox()
        for text, seconds in [('全程', 0), ('最近 30 s', 30), ('最近 60 s', 60)]:
            self.range.addItem(text, seconds)
        self.range.currentIndexChanged.connect(self.force_redraw)
        controls.addWidget(self.range)
        self.follow = QtWidgets.QCheckBox('刷新曲线')
        self.follow.setChecked(True)
        self.follow.setToolTip('取消后可缩放查看；后台记录继续')
        self.follow.toggled.connect(self.force_redraw)
        controls.addWidget(self.follow)
        layout.addLayout(controls)

        cards = QtWidgets.QHBoxLayout()
        self.card_values = {}
        for key, title_text, unit in [('velocity', '实际速度', 'm/s'),
                                      ('acceleration', '实际加速度 · 估计', 'm/s²'),
                                      ('tire', '实际前轮转角', '°'),
                                      ('remaining', '当前段剩余距离', 'm'),
                                      ('phase', '任务状态', '')]:
            frame = QtWidgets.QFrame()
            frame.setObjectName('card')
            box = QtWidgets.QVBoxLayout(frame)
            label = QtWidgets.QLabel(title_text)
            label.setStyleSheet('color:#7B8BA0; font-size:11px;')
            value = QtWidgets.QLabel('—')
            value.setStyleSheet('font-size:23px; font-weight:600; color:#18344A;')
            hint = QtWidgets.QLabel(unit)
            hint.setStyleSheet('color:#8B9AAF; font-size:10px;')
            box.addWidget(label)
            box.addWidget(value)
            box.addWidget(hint)
            cards.addWidget(frame, 1)
            self.card_values[key] = value
            if key == 'acceleration':
                self.acceleration_title = label
        layout.addLayout(cards)

        self.figure = Figure(figsize=(13, 6.1), facecolor='white')
        self.canvas = FigureCanvasQTAgg(self.figure)
        self.canvas.setMinimumHeight(420)
        self.axes = self.figure.subplots(2, 2)
        self.figure.subplots_adjust(left=.06, right=.985, bottom=.09, top=.945,
                                    hspace=.40, wspace=.18)
        self.path_axis, self.velocity_axis, self.acceleration_axis, self.tire_axis = self.axes.ravel()
        self.lines = {}
        for ax, title_text, ylabel in [
                (self.path_axis, '泊车轨迹 · 后轴中心', 'Y / m'),
                (self.velocity_axis, '速度对比', '速度 / m/s'),
                (self.acceleration_axis, '加速度对比', '加速度 / m/s²'),
                (self.tire_axis, '等效前轮转角', '转角 / °')]:
            ax.set_title(title_text, loc='left', fontsize=11, color='#263F56', pad=10)
            ax.set_ylabel(ylabel, color='#677A90')
            ax.grid(color='#E9EEF5', linewidth=.8)
            ax.tick_params(colors='#7A899C', labelsize=8)
            for spine in ax.spines.values():
                spine.set_color('#DFE6EF')
        self.path_axis.set_xlabel('X / m', color='#677A90')
        self.path_axis.set_aspect('equal', adjustable='datalim')
        self.lines['path_plan'], = self.path_axis.plot([], [], color=COLORS['plan'], lw=1.8, label='规划轨迹')
        self.lines['path_actual'], = self.path_axis.plot([], [], color=COLORS['actual'], lw=1.8, label='实际轨迹')
        self.lines['position'], = self.path_axis.plot([], [], 'o', color=COLORS['actual'], ms=5)
        self.path_axis.legend(loc='best', fontsize=8, framealpha=.9)
        for ax, fields in [
                (self.velocity_axis, [('plan_velocity_mps', '规划速度', 'plan'),
                                      ('target_velocity_mps', '控制目标', 'target'),
                                      ('actual_velocity_mps', '实际速度', 'actual')]),
                (self.acceleration_axis, [('plan_acceleration_mps2', '规划加速度', 'plan'),
                                          ('target_acceleration_mps2', '控制请求', 'target'),
                                          ('actual_acceleration_mps2', '实际加速度（估计）', 'actual')]),
                (self.tire_axis, [('plan_tire_deg', '规划转角', 'plan'),
                                  ('target_tire_deg', '控制转角', 'target'),
                                  ('actual_tire_deg', '实际转角', 'actual')])]:
            ax.set_xlabel('任务经过时间 / s', color='#677A90')
            for field, label, color in fields:
                self.lines[field], = ax.plot([], [], color=COLORS[color], lw=1.55,
                                             ls='--' if color == 'plan' else '-', label=label)
            ax.legend(loc='best', fontsize=8, framealpha=.9)
        layout.addWidget(self.canvas, 1)
        toolbar = NavigationToolbar2QT(self.canvas, self)
        toolbar.setMaximumHeight(32)
        layout.addWidget(toolbar)

        self.replay_bar = QtWidgets.QWidget()
        replay = QtWidgets.QHBoxLayout(self.replay_bar)
        replay.setContentsMargins(0, 0, 0, 0)
        self.play_button = QtWidgets.QPushButton('播放')
        self.play_button.clicked.connect(self.toggle_play)
        replay.addWidget(self.play_button)
        self.slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.slider.valueChanged.connect(self.force_redraw)
        replay.addWidget(self.slider, 1)
        self.replay_time = QtWidgets.QLabel('0.0 s')
        replay.addWidget(self.replay_time)
        self.replay_bar.hide()
        layout.addWidget(self.replay_bar)
        self.note = QtWidgets.QLabel(
            '规划值按车辆当前位置插值；控制目标保留控制器约束。实际加速度由速度平滑差分估计，非底盘默认零值。')
        self.note.setStyleSheet('font-size:11px; color:#8190A2;')
        layout.addWidget(self.note)
        self.statusBar().showMessage('记录文件：samples.csv / trajectories.csv / raw.bag / metadata.json')
        backend.error.connect(self.show_error)
        backend.notice.connect(lambda value: self.statusBar().showMessage(value))
        backend.loaded.connect(self.bag_loaded)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(200)

    def force_redraw(self, *_):
        self._force_redraw = True

    def task_changed(self, *_):
        self.offline_rows = []
        self.force_redraw()

    def connect_live(self):
        self.playing = False
        self.replay_bar.hide()
        self.backend.connect_live()
        self.force_redraw()

    def toggle_record(self):
        if self.backend.recorder is not None:
            self.backend.stop_recording()
        else:
            with self.backend.lock:
                self.backend.model.clear_history()
            self.backend.start_recording()
        self.force_redraw()

    def open_bag(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, '打开泊车记录', str(self.backend.output_dir), 'ROS 记录 (*.bag *.bag.active)')
        if path:
            self.backend.open_bag(path)

    def bag_loaded(self, _):
        self.offline_rows = []
        self.replay_bar.show()
        self.follow.setChecked(True)
        self.force_redraw()

    def toggle_play(self):
        self.playing = not self.playing
        if self.playing and self.slider.value() >= self.slider.maximum():
            self.slider.setValue(0)
        self.play_button.setText('暂停' if self.playing else '播放')
        self.force_redraw()

    def choose_folder(self):
        path = QtWidgets.QFileDialog.getExistingDirectory(self, '选择记录目录', str(self.backend.output_dir))
        if path:
            self.backend.output_dir = Path(path)
            self.statusBar().showMessage('后续记录目录：'+path)

    def selected_rows(self, snapshot):
        identity = self.task.currentData()
        rows = snapshot['rows']
        return rows if identity == -1 else [row for row in rows if row['task_id'] == identity]

    def export(self):
        snapshot = self.backend.poll()
        rows = self.selected_rows(snapshot)
        if not rows:
            self.statusBar().showMessage('当前没有可导出的采样数据')
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, '导出当前所选任务的完整数据',
            str(self.backend.output_dir/('parking_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.csv')),
            'CSV 数据 (*.csv)')
        if path:
            try:
                if not path.lower().endswith('.csv'):
                    path += '.csv'
                tasks = {row['task_id'] for row in rows}
                export_csv(path, rows, [p for p in snapshot['trajectories'] if p.task in tasks], snapshot['config'])
                self.statusBar().showMessage('已导出CSV、原始轨迹与数据来源说明：'+path)
            except Exception as error:
                self.show_error(str(error))

    def save_plot(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, '保存当前曲线', str(self.backend.output_dir/'parking_plot.png'), 'PNG 图片 (*.png)')
        if path:
            self.figure.savefig(path, dpi=180)
            self.statusBar().showMessage('已保存：'+path)

    def show_error(self, text):
        self.statusBar().showMessage('错误：'+text)
        self.statusBar().setToolTip(text)

    def refresh(self):
        snapshot = self.backend.poll()
        live = snapshot['live']
        receiving = live and snapshot['feedback_age'] < 1.
        text = '● 实时反馈正常' if receiving else ('● 等待底盘反馈' if live else '● '+snapshot['source'])
        self.connection.setText(text)
        self.connection.setStyleSheet('color:'+('#098A78' if receiving else '#8A96A6')+';')
        self.record_button.blockSignals(True)
        self.record_button.setChecked(snapshot['recording'])
        self.record_button.setText('停止并保存' if snapshot['recording'] else '开始新记录')
        self.record_button.setEnabled(live and not snapshot['loading'])
        self.record_button.blockSignals(False)
        self.open_button.setEnabled(not snapshot['loading'])
        self.live_button.setEnabled(not snapshot['loading'])
        identities = sorted({row['task_id'] for row in snapshot['rows']})
        if identities != self.task_ids:
            selected = self.task.currentData()
            self.task.blockSignals(True)
            self.task.clear()
            self.task.addItem('全部任务', -1)
            for identity in identities:
                self.task.addItem('任务 '+str(identity), identity)
            self.task.setCurrentIndex(max(0, self.task.findData(selected)))
            self.task.blockSignals(False)
            self.task_ids = identities
        rows = self.selected_rows(snapshot)
        if not live and rows:
            if len(rows) != len(self.offline_rows):
                self.offline_rows = rows
                self.slider.setRange(0, len(rows)-1)
                self.slider.setValue(len(rows)-1)
            if self.playing:
                target = rows[self.slider.value()]['timestamp']+.2
                position = int(np.searchsorted([row['timestamp'] for row in rows], target))
                self.slider.setValue(min(position, len(rows)-1))
                if self.slider.value() == len(rows)-1:
                    self.playing = False
                    self.play_button.setText('播放')
            rows = rows[:self.slider.value()+1]
        current = rows[-1] if rows and not live else snapshot['last_row']
        if current:
            for key, field in [('velocity', 'actual_velocity_mps'), ('acceleration', 'actual_acceleration_mps2'),
                               ('tire', 'actual_tire_deg'), ('remaining', 'remaining_m')]:
                self.card_values[key].setText(number(current[field]))
            self.card_values['phase'].setText(
                PHASES.get(snapshot['phase'], snapshot['phase'])[:20] if live else
                '回看 · 任务 '+str(current['task_id']))
        source = snapshot['config'].acceleration_source
        self.acceleration_title.setText('实际加速度 · '+('估计' if source == 'speed_derivative' else '底盘'))
        if source == 'chassis':
            self.note.setText('规划值按车辆当前位置插值；实际加速度使用底盘字段。前轮角均为等效前轮角，单位为度。')
            self.lines['actual_acceleration_mps2'].set_label('实际加速度（底盘）')
            self.acceleration_axis.legend(loc='best', fontsize=8)
        if (not self.follow.isChecked() or not self._force_redraw) and (
                not self.follow.isChecked() or snapshot['version'] == self.last_version):
            return
        self.last_version, self._force_redraw = snapshot['version'], False
        if not rows:
            for line in self.lines.values():
                line.set_data([], [])
            self.canvas.draw_idle()
            return
        origin = rows[0]['timestamp']
        duration = rows[-1]['timestamp']-origin
        self.replay_time.setText('%.1f s' % duration)
        span = self.range.currentData()
        visible = [row for row in rows if not span or row['timestamp'] >= rows[-1]['timestamp']-span]
        times = np.array([row['timestamp']-origin for row in visible])
        for field, line in self.lines.items():
            if field.startswith('path_') or field == 'position':
                continue
            x = times
            if field == 'actual_acceleration_mps2' and source == 'speed_derivative':
                x = np.array([row['acceleration_timestamp']-origin for row in visible])
            line.set_data(x, [row[field] for row in visible])
        tasks = {row['task_id'] for row in rows}
        plans = [p for p in snapshot['trajectories'] if p.task in tasks and
                 (live or p.created_at <= rows[-1]['timestamp']+.05)]
        xy = []
        for plan in plans:
            xy.extend(plan.points[:, :2].tolist()+[[np.nan, np.nan]])
        if xy:
            xy = np.asarray(xy)
            self.lines['path_plan'].set_data(xy[:, 0], xy[:, 1])
        else:
            self.lines['path_plan'].set_data([], [])
        actual_x, actual_y = [], []
        previous_task = None
        for row in rows:
            if previous_task is not None and row['task_id'] != previous_task:
                actual_x.append(np.nan)
                actual_y.append(np.nan)
            actual_x.append(row['x_m'])
            actual_y.append(row['y_m'])
            previous_task = row['task_id']
        self.lines['path_actual'].set_data(actual_x, actual_y)
        self.lines['position'].set_data([rows[-1]['x_m']], [rows[-1]['y_m']])
        for ax in self.axes.ravel():
            ax.relim()
            ax.autoscale_view()
            ax.margins(.06)
        for ax in [self.velocity_axis, self.acceleration_axis, self.tire_axis]:
            ax.set_xlim(max(0., duration-span) if span else 0., max(1., duration))
        self.canvas.draw_idle()

    def closeEvent(self, event):
        self.timer.stop()
        self.backend.close()
        event.accept()
