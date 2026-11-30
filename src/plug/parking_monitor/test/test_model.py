#!/usr/bin/env python3
"""验证时间基准、倒车符号、缺失值及记录可复读，不发布控制话题。"""

import csv
import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest

import numpy as np

from parking_monitor.model import AccelerationEstimator, Config, MonitorModel, Trajectory
from parking_monitor.storage import export_csv, SessionRecorder, read_bag


def trajectory(forward=True):
    direction = 1 if forward else -1
    return NS(is_forward_shift=forward, points=[
        NS(x=direction*x, y=0., v=direction*v, a=direction*a, kappa=.1,
           relative_time=float(i))
        for i, (x, v, a) in enumerate([(0., .6, -.2), (1., .4, -.4), (2., 0., 0.)])])


def pose(x):
    return NS(is_valid=True, location=NS(pose=NS(pose=NS(position=NS(x=x, y=0.)))))


def chassis(speed=.5, gear=1):
    return NS(gear_location=gear, current_velocity=speed, current_acceleration=0.,
              front_wheel_angle=8., throttle_pedal=2., brake_pedal=0.)


class MonitorChecks(unittest.TestCase):
    def test_projection_uses_original_a_and_signed_reverse_curvature(self):
        for forward in [True, False]:
            p = Trajectory(trajectory(forward), 1, 1, Config())
            d = 1 if forward else -1
            remaining, lateral, _, v, a, steer = p.project(d*.5, 0.)
            self.assertAlmostEqual(remaining, 1.5)
            self.assertAlmostEqual(lateral, 0.)
            self.assertAlmostEqual(v, d*math.sqrt(.26))
            self.assertAlmostEqual(a, -d*.3)
            self.assertAlmostEqual(steer, math.degrees(math.atan(d*4.0752487613*.1)))

    def test_duplicate_stationary_points_are_finite(self):
        t = trajectory()
        for p in t.points:
            p.x = p.y = p.v = p.a = 0.
        values = Trajectory(t, 1, 1, Config()).project(0., 0.)
        self.assertTrue(np.isfinite(values).all())
        self.assertEqual(values[0], 0.)

    def test_invalid_trajectory_does_not_become_a_plot(self):
        t = trajectory()
        t.points[0].a = float('nan')
        with self.assertRaises(ValueError):
            Trajectory(t, 1, 1, Config())

    def test_derivative_uses_real_intervals_and_center_timestamp(self):
        estimator = AccelerationEstimator(.2)
        for t in [1., 1.021, 1.053, 1.087, 1.122, 1.16, 1.2]:
            value, center = estimator.update(t, .7-.3*(t-1))
        self.assertAlmostEqual(value, -.3, places=8)
        self.assertTrue(1. < center < 1.2)
        value2, _ = estimator.update(1.2, .64)
        self.assertAlmostEqual(value2, -.3, places=8)
        self.assertTrue(math.isnan(estimator.update(.1, 0.)[0]))
        self.assertTrue(math.isnan(estimator.update(10., 1.)[0]))

    def test_plan_command_actual_are_independent_and_stale_values_are_missing(self):
        model = MonitorModel()
        model.consume('/trajectory', trajectory(), 1.)
        model.consume('/odomData', pose(.5), 1.)
        model.consume('/auto_chassis_drive_cmd', NS(velocity_target=.3, acc_target=-.1,
                                                   throttle_pedal=1., brake_pedal=0.), 1.)
        row = model.consume('/chassis', chassis(.48), 1.)
        self.assertAlmostEqual(row['plan_acceleration_mps2'], -.3)
        self.assertEqual(row['target_acceleration_mps2'], -.1)
        self.assertEqual(row['actual_velocity_mps'], .48)
        self.assertTrue(math.isnan(row['actual_acceleration_mps2']))
        stale = model.consume('/chassis', chassis(.4), 2.)
        self.assertTrue(math.isnan(stale['target_velocity_mps']))
        self.assertTrue(math.isnan(stale['plan_velocity_mps']))

    def test_default_zero_chassis_acceleration_is_not_assumed_measured(self):
        model = MonitorModel()
        model.consume('/trajectory', trajectory(), 1.)
        for t in np.linspace(1., 1.2, 11):
            row = model.consume('/chassis', chassis(.5-.2*(t-1)), t)
        self.assertAlmostEqual(row['actual_acceleration_mps2'], -.2, places=8)
        direct = MonitorModel(Config(acceleration_source='chassis'))
        self.assertEqual(direct.consume('/chassis', chassis(), 1.)['actual_acceleration_mps2'], 0.)

    def test_gear_change_resets_estimator_and_reverse_is_negative(self):
        model = MonitorModel()
        for t in np.linspace(1., 1.2, 11):
            model.consume('/chassis', chassis(.02), t)
        row = model.consume('/chassis', chassis(.02, 7), 1.22)
        self.assertEqual(row['actual_velocity_mps'], -.02)
        self.assertTrue(math.isnan(row['actual_acceleration_mps2']))

    def test_tasks_segments_and_completion_tail(self):
        model = MonitorModel(Config(tail_seconds=2.))
        model.consume('/open_space_task_reset', NS(), 1.)
        model.consume('/trajectory', trajectory(), 1.1)
        model.consume('/trajectory', trajectory(), 1.2)
        self.assertEqual(model.task_id, 1)
        self.assertEqual(model.trajectory_id, 1)
        model.consume('/trajectory', trajectory(False), 2.)
        self.assertEqual(model.task_id, 1)
        self.assertEqual(model.trajectory_id, 2)
        model.consume('/open_space_goal_reached', NS(), 3.)
        model.consume('/chassis', chassis(), 4.9)
        count = len(model.rows)
        model.consume('/chassis', chassis(), 5.1)
        self.assertEqual(len(model.rows), count)
        self.assertFalse(model.active)
        model.consume('/open_space_task_reset', NS(), 6.)
        self.assertEqual(model.task_id, 2)

    def test_csv_export_contains_source_and_original_trajectory(self):
        model = MonitorModel()
        model.consume('/trajectory', trajectory(), 1.)
        model.consume('/odomData', pose(.5), 1.)
        model.consume('/chassis', chassis(), 1.)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'sample.csv'
            export_csv(path, list(model.rows), model.trajectories, model.config)
            with path.open() as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(len(rows), 1)
            self.assertEqual(float(rows[0]['actual_tire_deg']), 8.)
            self.assertEqual(json.loads(path.with_suffix('.meta.json').read_text())['acceleration_source'],
                             'speed_derivative')
            self.assertTrue(path.with_suffix('.trajectory.csv').exists())

    def test_raw_bag_and_csv_round_trip(self):
        import rospy
        from planning_msgs.msg import TrajectoryPoint, TrajectoryPointArray
        from localization_msgs.msg import Localization
        from driver_msgs.msg import ChassisReport, DriveCmd
        model = MonitorModel()
        plan = TrajectoryPointArray()
        plan.is_forward_shift = True
        for p in trajectory().points:
            point = TrajectoryPoint()
            for name in ['x', 'y', 'v', 'a', 'kappa', 'relative_time']:
                setattr(point, name, getattr(p, name))
            plan.points.append(point)
        location = Localization()
        location.is_valid = True
        location.location.pose.pose.position.x = .5
        command = DriveCmd()
        command.velocity_target, command.acc_target = .3, -.1
        with tempfile.TemporaryDirectory() as folder:
            recorder = SessionRecorder(folder, model.config, 1)
            for topic, msg in [('/trajectory', plan), ('/odomData', location),
                               ('/auto_chassis_drive_cmd', command)]:
                model.consume(topic, msg, 10.)
                recorder.message(topic, msg, 10.)
            for time in np.linspace(10., 10.2, 11):
                feedback = ChassisReport()
                feedback.header.stamp = rospy.Time.from_sec(time)
                feedback.gear_location = 1
                feedback.current_velocity = .5-.2*(time-10.)
                feedback.front_wheel_angle = 8.
                row = model.consume('/chassis', feedback, time)
                recorder.message('/chassis', feedback, time)
                recorder.sample(row)
            recorder.close('test_complete')
            loaded = read_bag(recorder.folder/'raw.bag', Config())
            self.assertEqual(len(loaded.rows), 11)
            self.assertAlmostEqual(loaded.rows[-1]['actual_acceleration_mps2'], -.2)
            self.assertEqual(len(loaded.trajectories), 1)
            metadata = json.loads((recorder.folder/'metadata.json').read_text())
            self.assertTrue(metadata['complete'])
            self.assertEqual(metadata['samples'], 11)
            self.assertFalse((recorder.folder/'raw.bag.active').exists())

    def test_auto_record_manual_override_and_goal_close(self):
        import rospy
        from unittest.mock import patch
        from planning_msgs.msg import TrajectoryPoint, TrajectoryPointArray
        from std_msgs.msg import Empty
        from parking_monitor.backend import Backend
        plan = TrajectoryPointArray()
        plan.is_forward_shift = True
        plan.points = [TrajectoryPoint(x=0., v=.5), TrajectoryPoint(x=2.)]
        now = [10.]
        with tempfile.TemporaryDirectory() as folder, patch.object(rospy, 'get_time', lambda: now[0]):
            backend = Backend(folder)
            backend.live = True
            backend.receive('/open_space_task_reset', Empty())
            backend.receive('/trajectory', plan)
            self.assertIsNotNone(backend.recorder)
            first = backend.recorder.folder
            backend.stop_recording()
            plan.points[-1].x = 3.
            backend.receive('/trajectory', plan)
            self.assertIsNone(backend.recorder)
            now[0] = 20.
            backend.receive('/open_space_task_reset', Empty())
            self.assertIsNotNone(backend.recorder)
            second = backend.recorder.folder
            self.assertNotEqual(first, second)
            backend.receive('/open_space_goal_reached', Empty())
            now[0] = 22.1
            backend.poll()
            self.assertIsNone(backend.recorder)
            self.assertEqual(json.loads((second/'metadata.json').read_text())['finish_reason'], 'goal_reached')
            backend.close()


if __name__ == '__main__':
    unittest.main()
