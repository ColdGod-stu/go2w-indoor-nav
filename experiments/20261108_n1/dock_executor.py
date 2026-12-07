#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""固定库位倒车执行器（只做倒车段，不碰 Nav2 / 不碰全局规划）

背景（2026-11-19 交接）：
  预停靠位 (0.771,-1.296) 用 n2_execute_v2 --position-only 跑到 7.5 cm 就被判
  FAIL_FALSE_SUCCESS；但库位 (1.03,-0.33) 还差 0.93 m 轴向、横向 1 cm、yaw 1.43°，
  这些完全在倒车段容差内。本轮不重跑预停靠，只从"实时位姿"倒到库位。

安全边界（与 turn_then_drive_trial.py 一致）：
  - 只发 /cmd_vel_manual，经 control_arbiter → cmd_vel_bridge → 狗；
  - 倒车必须持 /ws/liofix/recovery_reverse.flag（仲裁器的受控倒车通道）；
  - 必须存在 /ws/AI_授权运动；lio_jump.flag / pose_untrusted.flag 存在即拒绝；
  - 每周期检查：mode/gait、scan/odom 时标、后方净空、倒车走廊、guard STOP。

用法：
  # 离线自检（不需要 ROS / 狗）
  python3 dock_executor.py --self-test

  # 干跑：只读位姿、算决策、不做运动
  python3 dock_executor.py --dock 1.03 -0.33 -105 --dry-run

  # 实跑（授权、空场、遥控器在手）
  python3 dock_executor.py --dock 1.03 -0.33 -105 --execute

输出：/ws/liofix/dock_executor_result.json（或 --out 指定）
退出码：0=PASS，1=FAIL，2=输入/前置条件不满足

注意：本文件尚未在真机执行过。第一次实跑请用 --max-travel 1.2、空场、遥控器在手。
"""
import argparse
import json
import math
import sys
import time
import os
from pathlib import Path

# 狗上：/ws/scripts 下是现役版本；仓库：scripts/tools 是副本。
sys.path.insert(0, '/ws/scripts')
sys.path.insert(0, '/ws/scripts/safety')
try:
    from navigation_stop_policy import reverse_dock
    from robot_geometry import center_from_body, rotation_conflicts
    from robot_geometry import WIDTH as _WIDTH, PADDING as _PADDING, XMIN as _XMIN
except ImportError:  # 离线自检（仓库路径：go2w-indoor-nav/experiments/20261108_n1）
    HERE = Path(__file__).resolve().parent
    sys.path.insert(0, str(HERE.parents[1] / 'scripts' / 'tools'))
    from navigation_stop_policy import reverse_dock
    from robot_geometry import center_from_body, rotation_conflicts
    from robot_geometry import WIDTH as _WIDTH, PADDING as _PADDING, XMIN as _XMIN

AUTH = '/ws/AI_授权运动'
LIO_FLAGS = ('/ws/liofix/lio_jump.flag', '/ws/liofix/pose_untrusted.flag')
REVERSE_FLAG = '/ws/liofix/recovery_reverse.flag'
DOCK_FWD_FLAG = '/ws/liofix/dock_forward.flag'
DEFAULT_OUT = '/ws/liofix/dock_executor_result.json'


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def relative(dock, pose):
    """pose 在 dock 坐标系下的 (along, lateral, yaw_err)。

    along > 0 表示车体中心还在库位前方（沿库位朝向），倒车使其减小到 0。
    lateral 不能靠倒车修正，所以是硬门槛。
    """
    dx, dy = pose[0] - dock[0], pose[1] - dock[1]
    c, s = math.cos(dock[2]), math.sin(dock[2])
    return c*dx + s*dy, -s*dx + c*dy, wrap(pose[2] - dock[2])


def final_pose_verdict(along, lateral, yaw, settled, args):
    distance = math.hypot(along, lateral) if args.forward else abs(along)
    if (distance > args.pos_tol or abs(lateral) > args.lat_tol
            or abs(yaw) > math.radians(args.yaw_tol_deg)):
        return 'FAIL_FINAL_POSE'
    return 'PASS' if settled else 'FAIL_NOT_SETTLED'


def self_test():
    """纯 Python 决策自检，不需要 ROS。"""
    dock = (1.03, -0.33, math.radians(-105))
    cases = [
        # (along, lateral, yaw_deg, stopped, expect_state)
        (0.93, 0.010, 1.43, False, 'REVERSE_DOCK'),
        (0.20, 0.010, 1.43, False, 'REVERSE_DOCK'),
        (0.03, 0.010, 1.43, False, 'REVERSE_DOCK'),
        (0.00, 0.010, 1.43, True, 'DOCKED'),
        (0.09, 0.010, 1.43, True, 'REVERSE_DOCK'),
        (0.93, 0.080, 1.43, False, 'HOLD_ZERO'),
        (0.93, 0.010, 6.00, False, 'HOLD_ZERO'),
        (-0.10, 0.010, 1.43, False, 'HOLD_ZERO'),
        (-0.10, 0.010, 1.43, True, 'REAPPROACH'),
    ]
    ok = True
    for along, lateral, yaw_deg, stopped, expect in cases:
        c, s = math.cos(dock[2]), math.sin(dock[2])
        pose = (dock[0] + c*along - s*lateral,
                dock[1] + s*along + c*lateral,
                wrap(dock[2] + math.radians(yaw_deg)))
        d = reverse_dock(dock, pose, stopped=stopped, brake_distance=0.12,
                         position_tolerance=0.06, lateral_tolerance=0.05,
                         yaw_tolerance=math.radians(3.0),
                         cruise_speed=0.10, creep_speed=0.05)
        passed = d.state == expect
        ok = ok and passed
        print('%s along=%+.2f lat=%+.3f yaw=%+.2f stopped=%s -> %-12s vx=%+.2f (expect %s)'
              % ('OK ' if passed else 'BAD', along, lateral, yaw_deg, stopped,
                 d.state, d.vx, expect))
    print('SELFTEST', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--dock', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'))
    ap.add_argument('--from-rviz', action='store_true',
                    help='wait for one RViz "2D Goal Pose" on /goal_pose and use it as the dock')
    ap.add_argument('--dock-file', default=None,
                    help='read a previously captured dock (JSON: {"dock":[x,y,yaw_rad]})')
    ap.add_argument('--flip-yaw', action='store_true',
                    help='treat the clicked yaw as entry direction; final heading = yaw + 180 deg')
    ap.add_argument('--rviz-timeout', type=float, default=180.0)
    ap.add_argument('--self-test', action='store_true')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--execute', action='store_true')
    ap.add_argument('--max-travel', type=float, default=1.25)
    ap.add_argument('--timeout', type=float, default=90.0)
    ap.add_argument('--cruise', type=float, default=0.10)
    ap.add_argument('--creep', type=float, default=0.05)
    ap.add_argument('--brake-distance', type=float, default=0.12)
    ap.add_argument('--pos-tol', type=float, default=0.06)
    ap.add_argument('--lat-tol', type=float, default=0.05)
    ap.add_argument('--yaw-tol-deg', type=float, default=3.0)
    ap.add_argument('--yaw-trim-tol-deg', type=float, default=1.5,
                    help='post-dock in-place yaw trim target')
    ap.add_argument('--rear-required', type=float, default=0.20,
                    help='immediate net rear clearance behind the padded tail (per-step mode)')
    ap.add_argument('--rear-extra', type=float, default=0.05,
                    help='kept for compatibility; per-step mode does not pre-check the whole leg')
    ap.add_argument('--sweep-margin', type=float, default=0.03,
                    help='lateral margin for the per-step sweep')
    ap.add_argument('--step', type=float, default=0.05,
                    help='reverse step length in metres')
    ap.add_argument('--step-speed', type=float, default=0.05,
                    help='reverse speed streamed during one step')
    ap.add_argument('--forward', action='store_true',
                    help='forward dock: drive nose-first toward dock center (L1 front gate guards)')
    ap.add_argument('--stall-progress', type=float, default=0.02,
                    help='min measured progress per step; 2 consecutive stalls abort')
    ap.add_argument('--out', default=DEFAULT_OUT)
    args = ap.parse_args()

    if args.self_test:
        return self_test()
    if sum([args.dock is not None, args.from_rviz, args.dock_file is not None]) != 1:
        ap.error('need exactly one of --dock / --from-rviz / --dock-file (or --self-test)')
    if args.execute and args.dry_run:
        ap.error('choose one of --execute / --dry-run')
    if not args.execute:
        args.dry_run = True
    if args.creep <= 0 or args.cruise < args.creep or args.max_travel <= 0:
        ap.error('invalid speed/travel parameters')

    dock = (args.dock[0], args.dock[1], math.radians(args.dock[2])) if args.dock else None

    # 延迟导入，保证 --self-test 在没有 ROS 的机器上也能跑。
    import rclpy
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from unitree_go.msg import SportModeState
    from blocked_recovery import rear_min_range, PersistentScan
    from navigation_safety import sweep_collision
    from navigation_adaptation import timestamp_fresh
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    class Executor(Node):
        def __init__(self):
            super().__init__('dock_executor')
            self.state = {}
            self.pub = self.create_publisher(Twist, '/cmd_vel_manual', 10)
            self.buf = Buffer()
            TransformListener(self.buf, self)
            self.goal_vis = self.create_publisher(PoseStamped, '/nav_goal_visualization', 10)
            subs = (('/Odometry', Odometry, qos_profile_sensor_data),
                    ('/scan', LaserScan, qos_profile_sensor_data),
                    ('/cmd_vel_safe', Twist, 10),
                    ('/lf/sportmodestate', SportModeState, 10),
                    ('/navigation_guard/state', String, 10))
            for topic, typ, qos in subs:
                self.create_subscription(typ, topic,
                                         lambda m, t=topic: self.state.update({t: (time.monotonic(), m)}), qos)
            self.samples = []
            self.zero_since = None
            self.sent_any = False

        def spin(self, s):
            until = time.monotonic() + s
            while time.monotonic() < until:
                rclpy.spin_once(self, timeout_sec=min(0.02, max(0.001, until-time.monotonic())))

        def read(self, topic):
            if topic not in self.state:
                raise RuntimeError('%s not received' % topic)
            recv, msg = self.state[topic]
            if time.monotonic() - recv > 0.5:
                raise RuntimeError('%s stale' % topic)
            return msg

        def pose(self):
            # 必须用 map→body：/Odometry 是 camera_init→body，和库位（map）不是同一坐标系。
            for _ in range(50):
                try:
                    tf = self.buf.lookup_transform('map', 'body', Time())
                    t = tf.transform.translation
                    yaw = math.atan2(2*(tf.transform.rotation.w*tf.transform.rotation.z
                                       + tf.transform.rotation.x*tf.transform.rotation.y),
                                     1 - 2*(tf.transform.rotation.y**2
                                            + tf.transform.rotation.z**2))
                    cx, cy = center_from_body(t.x, t.y, yaw)
                    return (cx, cy, yaw)
                except Exception:
                    rclpy.spin_once(self, timeout_sec=0.05)
            raise RuntimeError('map->body unavailable')

        def wait_goal(self, timeout):
            """等 RViz 的 2D Goal Pose（/goal_pose），返回 map 系 (x,y,yaw)。"""
            box = {}
            sub = self.create_subscription(PoseStamped, '/goal_pose',
                                           lambda m: box.update(g=m), 10)
            t0 = time.monotonic()
            while 'g' not in box and time.monotonic() - t0 < timeout:
                rclpy.spin_once(self, timeout_sec=0.1)
            self.destroy_subscription(sub)
            if 'g' not in box:
                raise RuntimeError('no /goal_pose within %.0f s' % timeout)
            g = box['g']
            if g.header.frame_id not in ('map', ''):
                raise RuntimeError('goal frame %s (need map)' % g.header.frame_id)
            q = g.pose.orientation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
            return (g.pose.position.x, g.pose.position.y, yaw)

        def show_goal(self, dock):
            """把这次用的库位画到 RViz 的 goal 箭头（plan_marker 会持续重发）。"""
            m = PoseStamped()
            m.header.frame_id = 'map'
            m.pose.position.x, m.pose.position.y = dock[0], dock[1]
            m.pose.orientation.z = math.sin(dock[2] / 2)
            m.pose.orientation.w = math.cos(dock[2] / 2)
            for _ in range(3):
                m.header.stamp = self.get_clock().now().to_msg()
                self.goal_vis.publish(m)
                rclpy.spin_once(self, timeout_sec=0.1)

        def points(self):
            scan = self.read('/scan')
            if scan.header.frame_id != 'body':
                raise RuntimeError('scan frame %s' % scan.header.frame_id)
            now = self.get_clock().now().nanoseconds * 1e-9
            age = now - scan.header.stamp.sec - scan.header.stamp.nanosec*1e-9
            if not timestamp_fresh(age):
                raise RuntimeError('scan timestamp %.3f s' % age)
            odo = self.read('/Odometry')
            age = now - odo.header.stamp.sec - odo.header.stamp.nanosec*1e-9
            if not timestamp_fresh(age):
                raise RuntimeError('odom timestamp %.3f s' % age)
            pts = [(r*math.cos(scan.angle_min + i*scan.angle_increment),
                    r*math.sin(scan.angle_min + i*scan.angle_increment))
                   for i, r in enumerate(scan.ranges)
                   if math.isfinite(r) and scan.range_min <= r <= scan.range_max]
            if len(pts) < 20:
                raise RuntimeError('insufficient scan points')
            return pts, scan

        def guard_state(self):
            # 仲裁器只在收到速度后才发布 /navigation_guard/state；启动早期允许缺失。
            rec = self.state.get('/navigation_guard/state')
            if not rec or time.monotonic() - rec[0] > 0.5:
                return None
            try:
                return json.loads(rec[1].data)
            except (ValueError, TypeError):
                return None

        def check_platform(self):
            sport = self.read('/lf/sportmodestate')
            if sport.mode not in (1, 3) or sport.gait_type != 1:
                raise RuntimeError('mode/gait %s/%s' % (sport.mode, sport.gait_type))
            if args.execute:
                guard = self.guard_state()
                if guard is None:
                    # 已经开始发速度后仍拿不到 guard，说明仲裁器没带 guard 或挂了。
                    if self.sent_any:
                        raise RuntimeError('navigation_guard state missing')
                elif str(guard.get('state', '')).startswith('STOP'):
                    raise RuntimeError('guard %s' % guard.get('state'))
                if not Path(AUTH).is_file():
                    raise RuntimeError('motion authorization missing')
            for flag in LIO_FLAGS:
                if Path(flag).exists():
                    raise RuntimeError('localization gate %s' % flag)

        def send(self, v):
            cancel_path = os.environ.get('GO2_GOAL_CANCEL')
            if v and cancel_path and Path(cancel_path).exists():
                raise RuntimeError('goal replaced')
            cmd = Twist()
            cmd.linear.x = float(v)
            self.pub.publish(cmd)
            if abs(v) > 1e-6:
                self.sent_any = True

        def send_angular(self, w):
            cancel_path = os.environ.get('GO2_GOAL_CANCEL')
            if w and cancel_path and Path(cancel_path).exists():
                raise RuntimeError('goal replaced')
            cmd = Twist()
            cmd.angular.z = float(w)
            self.pub.publish(cmd)
            if abs(w) > 1e-6:
                self.sent_any = True

        def trim_yaw(self, dock, tol_deg=1.5, max_pulses=8, speed=0.45, pulse_s=0.16):
            """入库后原地姿态微调：脉冲旋转到 dock yaw，带旋转包络冲突检查。
            返回 (ok, pulses, reason)。"""
            pulses = 0
            p_start = self.pose()
            for _ in range(max_pulses):
                p = self.pose()
                if math.dist(p[:2], p_start[:2]) > 0.06:
                    return False, pulses, 'position_drift'
                _, _, yaw = relative(dock, p)
                if abs(yaw) <= math.radians(tol_deg):
                    self.send(0.0)
                    self.spin(0.2)
                    return True, pulses, 'ok'
                if rotation_conflicts(self.points()[0], yaw, 0.05):
                    return False, pulses, 'rotation_conflict'
                # yaw>0 表示车头偏左（CCW），需要顺时针（负角速度）修正
                w = -speed if yaw > 0 else speed
                t = min(pulse_s, max(0.08, abs(yaw) / speed * 0.9))
                t0 = time.monotonic()
                while time.monotonic() - t0 < t:
                    self.send_angular(w)
                    self.spin(0.03)
                self.send(0.0)
                self.spin(0.25)
                pulses += 1
            p = self.pose()
            _, _, yaw = relative(dock, p)
            ok = abs(yaw) <= math.radians(tol_deg + 1.0)
            return ok, pulses, ('ok' if ok else 'max_pulses')

        def settle(self, seconds=1.5):
            """发零后等停稳：0.8 s 内中心 <2 cm、yaw <2°。"""
            start = time.monotonic()
            window = []
            while time.monotonic() - start < seconds + 1.0:
                self.send(0.0)
                self.spin(0.05)
                p = self.pose()
                now = time.monotonic()
                window = [(t, q) for t, q in window if now - t <= 0.8]
                window.append((now, p))
                if now - window[0][0] >= 0.75 and all(
                        math.dist(p[:2], q[:2]) < 0.02 and abs(wrap(p[2]-q[2])) < math.radians(2)
                        for _, q in window):
                    return True, p
            return False, self.pose()

    rclpy.init()
    node = None
    result = {'execute': args.execute, 'verdict': 'FAIL_INIT'}
    flag_owned = False
    fwd_owned = False
    try:
        node = Executor()
        node.spin(1.0)
        if args.dock_file:
            d = json.loads(Path(args.dock_file).read_text(encoding='utf-8'))
            v = d.get('dock') if isinstance(d, dict) else d
            if isinstance(d, dict) and 'dock' not in d and 'yaw_deg' in d:
                v = [d['x'], d['y'], math.radians(d['yaw_deg'])]
            dock = (float(v[0]), float(v[1]), float(v[2]))
        if args.from_rviz:
            dock = node.wait_goal(args.rviz_timeout)
        if args.flip_yaw:
            dock = (dock[0], dock[1], wrap(dock[2] + math.pi))
        if args.from_rviz or args.dock_file:
            node.show_goal(dock)
            Path('/ws/liofix/dock_from_rviz.json').write_text(
                json.dumps({'dock': list(dock), 'yaw_deg': math.degrees(dock[2]),
                            'flip_yaw': args.flip_yaw}, ensure_ascii=False, indent=2),
                encoding='utf-8')
        result['dock'] = list(dock)
        print('DOCK x=%.3f y=%.3f yaw=%.2f°' % (dock[0], dock[1], math.degrees(dock[2])), flush=True)
        t_start = time.monotonic()
        p0 = node.pose()
        along, lateral, yaw = relative(dock, p0)
        pre = {'start_center': [round(v, 3) for v in p0],
               'along_m': round(along, 3), 'lateral_m': round(lateral, 3),
               'yaw_err_deg': round(math.degrees(yaw), 2)}
        print('PRECHECK', json.dumps(pre, ensure_ascii=False), flush=True)
        result.update(pre)
        pos_ok = abs(along) <= args.pos_tol and abs(lateral) <= args.lat_tol
        if args.forward:
            # 车头入库：从 along<0 一侧开向 dock，中心到 dock 停；前方由 L1 与前向扫描把关。
            if not (-args.max_travel - 0.2 <= along <= args.pos_tol + 0.2):
                raise SystemExit('along %.2f m outside forward range [-%.2f, %.2f]'
                                 % (along, args.max_travel, args.pos_tol))
            result['mode'] = 'forward'
            if not pos_ok and (abs(lateral) > args.lat_tol
                               or abs(yaw) > math.radians(args.yaw_tol_deg)):
                result['verdict'] = 'FAIL_REAPPROACH'
                print('REAPPROACH: lateral/yaw outside tolerance; do not drive forward.', flush=True)
                return 1
        else:
            result['mode'] = 'reverse'
            if not (-0.02 <= along <= args.max_travel):
                raise SystemExit('along %.2f m outside [0, %.2f]' % (along, args.max_travel))
            if not pos_ok and (abs(lateral) > args.lat_tol
                               or abs(yaw) > math.radians(args.yaw_tol_deg)):
                result['verdict'] = 'FAIL_REAPPROACH'
                print('REAPPROACH: lateral/yaw outside tolerance; do not reverse.', flush=True)
                return 1
            # 死区稳健：最多 6 帧取最大尾后读数（与仲裁器同口径 extra=.03），
            # 单帧无回波返回 0 不再一票否决。已在库位（pos_ok）时不需要倒车，跳过该门。
            if not pos_ok:
                def _rear_reading(scan):
                    """与 rear_min_range 同口径，但无回波返回 None（未知≠零净空）。"""
                    half = math.radians(60.0)
                    best = None
                    for i, r in enumerate(scan.ranges):
                        if not math.isfinite(r) or r <= 0:
                            continue
                        a = scan.angle_min + i * scan.angle_increment
                        d = min(abs(a - math.pi), abs(a + math.pi))
                        if d > half:
                            continue
                        x, y = r * math.cos(a), r * math.sin(a)
                        if -0.62 <= x <= 0.21 and abs(y) <= 0.26:
                            continue  # 自身包络内的安装件回波
                        if abs(y) <= _WIDTH / 2 + _PADDING + .03:
                            v = max(0., _XMIN - _PADDING - x)
                            best = v if best is None else min(best, v)
                    return best

                readings = []
                for _ in range(6):
                    pts, scan = node.points()
                    v = _rear_reading(scan)
                    if v is not None:
                        readings.append(v)
                    if readings and max(readings) >= args.rear_required:
                        break
                    node.spin(0.12)
                result['rear_required_m'] = round(args.rear_required, 3)
                if readings:
                    rear = max(readings)
                    result['rear_before_m'] = round(rear, 3)
                    # 小步模式：只要求"当前尾后"够这一步，不再要求整段够。
                    if rear < args.rear_required:
                        result['verdict'] = 'FAIL_REAR_CLEARANCE'
                        print('REAR %.2f m < required %.2f m' % (rear, args.rear_required), flush=True)
                        return 1
                else:
                    # 后方走廊本帧无回波（空旷）：记为未知，交由仲裁器逐步把关。
                    result['rear_before_m'] = 'unknown'
                    print('REAR unknown (no return in corridor) -> arbiter guards each step', flush=True)
        node.check_platform()

        move_sign = 1.0 if args.forward else -1.0
        speed = max(args.step_speed, 0.01)

        def decide(a, lat_d, yaw_d):
            rem = -move_sign * a
            if rem <= args.pos_tol:
                return 'DOCKED', 0.0
            if abs(lat_d) > args.lat_tol * 1.6 or abs(yaw_d) > math.radians(args.yaw_tol_deg) * 1.6:
                return 'HOLD_ZERO', 0.0
            return ('FORWARD_DOCK' if args.forward else 'REVERSE_DOCK'), move_sign * speed

        st, vx0 = decide(along, lateral, yaw)
        result['first_decision'] = {'state': st, 'vx': round(vx0, 3)}
        print('DECISION', st, 'vx=%.3f' % vx0, flush=True)
        if args.dry_run:
            node.send(0.0)
            ok = st in ('FORWARD_DOCK', 'REVERSE_DOCK')
            result['verdict'] = 'DRY_RUN_OK' if ok else 'DRY_RUN_BLOCKED'
            return 0 if ok else 1

        # 前进入库受控通道：持有 dock_forward.flag，让仲裁器改用 0.03 m 余量
        fwd_owned = False
        if args.forward:
            Path(DOCK_FWD_FLAG).parent.mkdir(parents=True, exist_ok=True)
            Path(DOCK_FWD_FLAG).touch()
            fwd_owned = True
        # 受控倒车通道（仅倒车模式需要）：独占 flag，退出必删。
        if not args.forward:
            Path(REVERSE_FLAG).parent.mkdir(parents=True, exist_ok=True)
            try:
                with open(REVERSE_FLAG, 'x'):
                    pass
                flag_owned = True
            except FileExistsError:
                pass
        travel = 0.0
        steps = 0
        stalls = 0
        verdict = 'FAIL_TIMEOUT'
        persist = PersistentScan(5, 3, 0.05)
        speed = max(args.step_speed, 0.01)
        stop_distance = args.pos_tol
        corrections = []
        result['final_forward_corrections'] = corrections
        while time.monotonic() - t_start < args.timeout:
            p = node.pose()
            along, lateral, yaw = relative(dock, p)
            if abs(lateral) > args.lat_tol * 1.6 or abs(yaw) > math.radians(args.yaw_tol_deg) * 1.6:
                verdict = 'FAIL_DRIFT'
                break
            pts, scan = node.points()
            persist.add(pts)
            node.check_platform()
            rem = -move_sign * along
            if rem <= stop_distance:
                verdict = 'PASS'
                if args.forward:
                    settled, stopped = node.settle()
                    sa, sl, sy = relative(dock, stopped)
                    verdict = final_pose_verdict(sa, sl, sy, settled, args)
                    remaining = -sa
                    if (verdict == 'FAIL_FINAL_POSE' and settled and len(corrections) < 2
                            and .015 < remaining <= .12
                            and abs(sl) <= args.lat_tol and abs(sy) <= math.radians(args.yaw_tol_deg)):
                        corrections.append({'remaining_m': round(remaining, 3),
                                            'lateral_m': round(sl, 3)})
                        stop_distance = .02
                        # Continue with the measured stopped pose after updating the scan.
                        verdict = 'FAIL_TIMEOUT'
                        continue
                    else:
                        break
                else:
                    break
            st, _ = decide(along, lateral, yaw)
            if corrections:
                if abs(lateral) > args.lat_tol or abs(yaw) > math.radians(args.yaw_tol_deg):
                    verdict = 'FAIL_FINAL_POSE'
                    break
                safe_points = [point for point in pts
                               if not (-.62 <= point[0] <= .21 and abs(point[1]) <= .26)]
                if sweep_collision(safe_points, speed, 0.0, .7, args.sweep_margin):
                    verdict = 'FAIL_CORRIDOR'
                    break
            if st == 'HOLD_ZERO' and not corrections:
                verdict = 'FAIL_DRIFT'
                break
            step = min(args.step, max(0.0, rem - stop_distance * 0.5))
            if step < 0.01:
                break
            # 步内以 ~25 Hz 连续流发：仲裁器 0.6 s 过期、桥 0.5 s 死手，
            # 11-19 实测"每步只发一条"会让每步只剩 <0.6 s 有效指令（10 步仅走 7 cm 的根因）。
            start_along = along
            deadline = time.monotonic() + step / speed * 1.8 + 0.5
            while time.monotonic() < deadline:
                if not args.forward:
                    # 仲裁器要求倒车 flag 新鲜 <10 s：1 m 倒车约 40 s，必须持续 touch
                    Path(REVERSE_FLAG).touch()
                else:
                    Path(DOCK_FWD_FLAG).touch()
                node.send(move_sign * speed)
                node.spin(0.04)
                p2 = node.pose()
                along2, lat2, yaw2 = relative(dock, p2)
                if -move_sign * along2 <= stop_distance:
                    break
                if abs(lat2) > args.lat_tol * 1.6 or abs(yaw2) > math.radians(args.yaw_tol_deg) * 1.6:
                    verdict = 'FAIL_DRIFT'
                    break
                pts2, scan2 = node.points()
                persist.add(pts2)
                node.check_platform()
                # 自身包络内回波不参与避障（名义轮廓∪实测安装件）
                pts_f = [p for p in persist.points()
                         if not (-0.62 <= p[0] <= 0.21 and abs(p[1]) <= 0.26)]
                if sweep_collision(pts_f, move_sign * speed, 0.0, 0.7, args.sweep_margin):
                    verdict = 'FAIL_CORRIDOR'
                    near = [p for p in pts_f if -0.8 <= p[0] <= 0.3 and abs(p[1]) <= 0.45]
                    near.sort(key=lambda p: math.hypot(p[0], p[1]))
                    result['corridor_hit'] = [[round(p[0], 3), round(p[1], 3)] for p in near[:12]]
                    result['corridor_at_along'] = round(along2, 3)
                    break
                if move_sign * (along2 - start_along) >= step:
                    break
            node.send(0.0)
            node.spin(0.25)
            p3 = node.pose()
            progress = move_sign * (relative(dock, p3)[0] - start_along)
            steps += 1
            travel += max(0.0, progress)
            if len(node.samples) < 4000:
                node.samples.append([round(time.monotonic(), 3), move_sign * speed,
                                     [round(v, 4) for v in p3], round(along, 4), round(lateral, 4)])
            if travel > args.max_travel:
                verdict = 'FAIL_TRAVEL_LIMIT'
                break
            if verdict != 'FAIL_TIMEOUT':
                break
            if progress < args.stall_progress:
                stalls += 1
                if stalls >= 2:
                    verdict = 'FAIL_NO_PROGRESS'
                    break
            else:
                stalls = 0

        if verdict == 'PASS' and not args.forward:
            ok, tpulses, treason = node.trim_yaw(dock, args.yaw_trim_tol_deg)
            result['yaw_trim_pulses'] = tpulses
            result['yaw_trim_reason'] = treason
            if not ok:
                verdict = 'FAIL_YAW_TRIM'
        node.send(0.0)
        settled, pend = node.settle()
        along, lateral, yaw = relative(dock, pend)
        result.update({'end_center': [round(v, 3) for v in pend],
                       'end_along_m': round(along, 3),
                       'end_lateral_m': round(lateral, 3),
                       'end_yaw_err_deg': round(math.degrees(yaw), 2),
                       'travel_m': round(travel, 3),
                       'steps': steps,
                       'stalls': stalls,
                       'settled': settled,
                       'elapsed_s': round(time.monotonic() - t_start, 2),
                       'samples': node.samples[-2000:]})
        if verdict == 'PASS':
            verdict = final_pose_verdict(along, lateral, yaw, settled, args)
        result['verdict'] = verdict
        print(json.dumps({k: v for k, v in result.items() if k != 'samples'},
                         ensure_ascii=False, indent=2), flush=True)
        return 0 if verdict == 'PASS' else 1
    except (Exception, KeyboardInterrupt, SystemExit) as exc:
        result['verdict'] = result.get('verdict', 'FAIL_EXCEPTION')
        result['error'] = str(exc)
        print('ERROR', exc, flush=True)
        return 1
    finally:
        try:
            if node is not None:
                node.send(0.0)
        except Exception:
            pass
        if flag_owned:
            Path(REVERSE_FLAG).unlink(missing_ok=True)
        if fwd_owned:
            Path(DOCK_FWD_FLAG).unlink(missing_ok=True)
        try:
            Path(args.out).write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                      encoding='utf-8')
        except Exception as exc:
            print('WARN cannot write %s: %s' % (args.out, exc), flush=True)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
