"""Offline regression for forward docking. No ROS or robot connection required."""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts' / 'tools'))
import dock_sequence as sequence
from dock_executor import final_pose_verdict

DOCK = (0.902242, 0.022219, math.radians(-89.665915))
START = (0.886, 0.777, 0.747)
ARGS = SimpleNamespace(reverse_max_travel=1.6, pos_tol=.03, lat_tol=.03,
                       yaw_tol_deg=3., forward=True)


class DockSequenceTest(unittest.TestCase):
    def test_real_stop_reuses_stage_without_planner(self):
        with patch.dict(sys.modules, {'probe_goal_dirs': None}):
            stage, _, already_there = sequence.select_stage(
                Mock(pose=Mock(return_value=START)), DOCK, [.30, .45, .60, .75], ARGS)
        self.assertTrue(already_there)
        self.assertAlmostEqual(math.dist(stage[:2], START[:2]), .013, places=2)

    def test_off_axis_or_past_goal_does_not_reuse_stage(self):
        for pose in ((.80, .777, .747), (.902, -.73, .747)):
            with self.subTest(pose=pose), patch.dict(sys.modules, {'probe_goal_dirs': None}):
                with self.assertRaises(ModuleNotFoundError):
                    sequence.select_stage(Mock(pose=Mock(return_value=pose)), DOCK, [.75], ARGS)

    def test_main_handoff_uses_entry_gate_before_turn_and_after_correction(self):
        for outcome in (None, 'occupied sweep', 'unknown sweep', 'map->body pose stale'):
            with self.subTest(outcome=outcome):
                seq = Mock()
                seq.node.pose.side_effect = [START, START, START,
                                             (.83, .777, DOCK[2])]
                seq.node.settle.return_value = True, START
                seq.node.turn_to.return_value = True, 2
                seq.node.realign.return_value = (.901, .777, DOCK[2])
                gate = Mock(return_value=outcome)
                if outcome == 'map->body pose stale':
                    gate.side_effect = RuntimeError(outcome)
                argv = ['dock_sequence.py', '--execute', '--forward', '--stage-distance', '.30',
                        '--pos-tol', '.03', '--lat-tol', '.03', '--dock',
                        str(DOCK[0]), str(DOCK[1]), str(math.degrees(DOCK[2]))]
                ros = Mock()
                with patch.dict(sys.modules, {'rclpy': ros, 'probe_goal_dirs': None}), \
                     patch.object(sys, 'argv', argv), patch.object(sys, 'path', sys.path.copy()), \
                     patch.object(sequence, 'Seq', return_value=seq), \
                     patch.object(sequence, 'verify_entry', gate), \
                     patch.object(sequence.subprocess, 'Popen') as approach, \
                     patch.object(sequence.subprocess, 'run',
                                  return_value=SimpleNamespace(returncode=0, stdout='', stderr='')) as entry, \
                     patch.object(Path, 'write_text') as report, patch('builtins.print'):
                    code = sequence.main()
                approach.assert_not_called()
                verdict = json.loads(report.call_args.args[0])['verdict']
                if outcome is None:
                    self.assertEqual((code, verdict, gate.call_count), (0, 'PASS', 2))
                    seq.node.turn_to.assert_called_once()
                    seq.node.realign.assert_called_once()
                    entry.assert_called_once()
                else:
                    self.assertEqual((code, verdict), (1, 'FAIL_ENTRY_CHECK'))
                    seq.node.turn_to.assert_not_called()
                    entry.assert_not_called()

    def test_final_pose_uses_radial_error_and_settle(self):
        for along, lat, yaw, settled, expected in (
            (.018, .020, 2.9, True, 'PASS'),
            (.025, .025, 2.9, True, 'FAIL_FINAL_POSE'),
            (.010, .010, 3.1, True, 'FAIL_FINAL_POSE'),
            (.010, .010, 2.0, False, 'FAIL_NOT_SETTLED'),
        ):
            with self.subTest(expected=expected):
                self.assertEqual(final_pose_verdict(along, lat, math.radians(yaw), settled, ARGS),
                                 expected)

    def test_sweep_checks_occupancy_observation_and_freshness(self):
        for cost, ray, stamp, expected in (
            (0, math.inf, 10, None),
            (254, 9., 10, 'occupied sweep'),
            (255, math.inf, 10, 'unknown sweep'),
            (255, 9., 10, None),
            (0, 9., 7, 'local costmap stale'),
        ):
            with self.subTest(cost=cost, ray=ray, stamp=stamp):
                clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**10))
                origin = SimpleNamespace(position=SimpleNamespace(x=-3., y=-3.))
                metadata = SimpleNamespace(update_time=SimpleNamespace(sec=stamp, nanosec=0),
                                           resolution=.10, origin=origin, size_x=60, size_y=60)
                costmap = SimpleNamespace(metadata=metadata, data=[cost]*3600,
                                          header=SimpleNamespace(frame_id='map'))
                scan_stamps = iter(SimpleNamespace(sec=10, nanosec=i) for i in range(10))
                node = Mock()
                node.get_clock.return_value = clock
                node.pose.return_value = START
                node.buf.lookup_transform.return_value.transform.translation.x = 0.
                node.buf.lookup_transform.return_value.transform.translation.y = 0.
                node.create_client.return_value.call_async.return_value.result.return_value.map = costmap
                node.read.side_effect = lambda _: SimpleNamespace(
                    header=SimpleNamespace(stamp=next(scan_stamps), frame_id='body'),
                    angle_min=-math.pi, angle_increment=math.tau/360,
                    range_min=.05, range_max=10., ranges=[ray]*361)
                modules = {'rclpy': Mock(), 'rclpy.time': Mock(), 'nav2_msgs.srv': Mock(),
                           'probe_goal_dirs': SimpleNamespace(yaw_of=lambda _: 0.)}
                with patch.dict(sys.modules, modules), patch.object(
                        sequence.time, 'monotonic', side_effect=[0., .2, .4, .6, 2.1]):
                    args = SimpleNamespace(rotation_margin=.05, sweep_margin=.05)
                    if expected and expected != 'unknown sweep':
                        with self.assertRaisesRegex(RuntimeError, expected):
                            sequence.verify_entry(node, DOCK, args)
                    else:
                        result = sequence.verify_entry(node, DOCK, args)
                        if expected:
                            self.assertIn(expected, result)
                        else:
                            self.assertIsNone(result)


if __name__ == '__main__':
    unittest.main()
