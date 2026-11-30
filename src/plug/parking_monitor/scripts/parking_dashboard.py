#!/usr/bin/env python3
"""泊车过程监控入口；支持无ROS Master的离线记录查看。"""

import argparse
from pathlib import Path
import signal
import sys

import rospy
import rospkg
from PyQt5 import QtCore, QtWidgets

from parking_monitor.backend import Backend
from parking_monitor.model import Config
from parking_monitor.window import Dashboard


def main():
    package = Path(rospkg.RosPack().get_path('parking_monitor'))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', default=str(package.parents[2]/'logs/parking_monitor'))
    parser.add_argument('--auto-record', choices=['true', 'false'], default='true')
    parser.add_argument('--acceleration-source', choices=['speed_derivative', 'chassis'], default='speed_derivative')
    parser.add_argument('--acceleration-window', type=float, default=.2)
    parser.add_argument('--wheel-base', type=float, default=4.0752487613)
    parser.add_argument('--steering-ratio', type=float, default=1.)
    parser.add_argument('--offline', action='store_true')
    parser.add_argument('--bag')
    parser.add_argument('--screenshot', help='用于离线界面验证，保存完整窗口截图')
    parser.add_argument('--exit-after', type=float, default=0., help='用于界面验证，指定秒数后关闭')
    args = parser.parse_args(rospy.myargv()[1:])
    if args.wheel_base <= 0 or args.steering_ratio <= 0 or args.acceleration_window <= 0:
        parser.error('轴距、转向比例和加速度窗口必须为正')
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_EnableHighDpiScaling, True)
    app = QtWidgets.QApplication(sys.argv[:1])
    config = Config(wheel_base=args.wheel_base, steering_ratio=args.steering_ratio,
                    acceleration_window=args.acceleration_window,
                    acceleration_source=args.acceleration_source)
    backend = Backend(args.output_dir, config, args.auto_record == 'true')
    window = Dashboard(backend)
    # roslaunch关闭节点或终端Ctrl+C时也走窗口关闭流程，完整写出CSV/bag。
    signal.signal(signal.SIGINT, lambda *_: window.close())
    signal.signal(signal.SIGTERM, lambda *_: window.close())
    window.show()
    if args.screenshot:
        def capture(_=None):
            def save():
                window.refresh()
                app.processEvents()
                path = Path(args.screenshot)
                path.parent.mkdir(parents=True, exist_ok=True)
                window.grab().save(str(path))
            QtCore.QTimer.singleShot(500, save)
        backend.loaded.connect(capture)
        if not args.bag:
            capture()
    if args.bag:
        backend.open_bag(args.bag)
    elif not args.offline:
        backend.connect_live()
    if args.exit_after > 0:
        QtCore.QTimer.singleShot(int(args.exit_after*1000), window.close)
    return app.exec_()


if __name__ == '__main__':
    sys.exit(main())
