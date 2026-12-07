#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""固定库位三段式：Nav2 到准备位 -> 自己转身到库位朝向 -> 倒车入库。

用法：
  # 只看计划，不动狗
  python3 dock_sequence.py --dock 0.594 -1.483 90.25 --dry-run
  # 用 RViz 选的点
  python3 dock_sequence.py --dock-file /ws/liofix/dock_from_rviz.json --execute

前提：已武装（仲裁器 + 桥 + 授权）。倒车段复用 dock_executor.py。
"""
import argparse
import json
import math
import os
import signal
import subprocess
import tempfile
import sys
import time
from pathlib import Path

sys.path.insert(0, '/ws/scripts')
from robot_geometry import body_from_center, center_from_body, rotation_conflicts, footprint
from navigation_adaptation import timestamp_fresh
from blocked_recovery import PersistentScan

AUTH = '/ws/AI_授权运动'
LIO_FLAGS = ('/ws/liofix/lio_jump.flag', '/ws/liofix/pose_untrusted.flag')


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def relative(dock, pose):
    dx, dy = pose[0] - dock[0], pose[1] - dock[1]
    c, s = math.cos(dock[2]), math.sin(dock[2])
    return c*dx + s*dy, -s*dx + c*dy, wrap(pose[2] - dock[2])


def forward_axis_ok(along, lateral, yaw, lateral_limit):
    """Check the lateral error now and at the goal's longitudinal coordinate."""
    projected_lateral = lateral + max(0.0, -along) * math.tan(yaw)
    return max(abs(lateral), abs(projected_lateral)) <= lateral_limit


class Seq:
    def __init__(self, args):
        import rclpy
        from geometry_msgs.msg import Twist
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String
        from unitree_go.msg import SportModeState
        from tf2_ros import Buffer, TransformListener

        class Node_(Node):
            def __init__(self):
                super().__init__('dock_sequence')
                self.state = {}
                self.buf = Buffer()
                TransformListener(self.buf, self)
                self.pub = self.create_publisher(Twist, '/cmd_vel_manual', 10)
                self.persist = PersistentScan(5, 3, 0.05)
                for topic, typ, qos in (('/scan', LaserScan, qos_profile_sensor_data),
                                        ('/lf/sportmodestate', SportModeState, 10),
                                        ('/navigation_guard/state', String, 10)):
                    self.create_subscription(typ, topic,
                                             lambda m, k=topic: self.state.update({k: (time.monotonic(), m)}), qos)

            def spin(self, s):
                end = time.monotonic() + s
                while time.monotonic() < end:
                    rclpy.spin_once(self, timeout_sec=min(0.05, max(0.001, end - time.monotonic())))

            def read(self, k):
                r = self.state.get(k)
                if not r or time.monotonic() - r[0] > 0.5:
                    raise RuntimeError(k + ' stale')
                return r[1]

            def pose(self):
                from rclpy.time import Time
                deadline = time.monotonic()+2.5
                error = None
                while time.monotonic()<deadline:
                    try:
                        tf = self.buf.lookup_transform('map', 'body', Time())
                        stamp = tf.header.stamp
                        age = self.get_clock().now().nanoseconds*1e-9 - stamp.sec - stamp.nanosec*1e-9
                        if not timestamp_fresh(age):
                            raise RuntimeError('map->body pose stale')
                        t, q = tf.transform.translation, tf.transform.rotation
                        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
                        return (*center_from_body(t.x, t.y, yaw), yaw)
                    except Exception as exc:
                        error = exc
                        self.spin(0.05)
                raise RuntimeError(f'map->body unavailable: {error}')

            def send(self, v=0.0, w=0.0, vy=0.0):
                cancel_path = os.environ.get('GO2_GOAL_CANCEL')
                if (v or w or vy) and cancel_path and Path(cancel_path).exists():
                    raise RuntimeError('goal replaced')
                m = Twist()
                m.linear.x = float(v)
                m.linear.y = float(vy)
                m.angular.z = float(w)
                self.pub.publish(m)

            def settle(self):
                t0 = time.monotonic()
                win = []
                while time.monotonic() - t0 < 4.0:
                    self.send(0, 0)
                    self.spin(0.05)
                    p = self.pose()
                    now = time.monotonic()
                    win = [(t, q) for t, q in win if now - t <= 0.8]
                    win.append((now, p))
                    if now - win[0][0] >= 0.75 and all(
                            math.dist(p[:2], q[:2]) < 0.02 and abs(wrap(p[2]-q[2])) < math.radians(2)
                            for _, q in win):
                        return True, p
                return False, self.pose()

            def check(self):
                if not Path(AUTH).is_file():
                    raise RuntimeError('no motion authorization')
                for f in LIO_FLAGS:
                    if Path(f).exists():
                        raise RuntimeError('localization gate ' + f)
                s = self.read('/lf/sportmodestate')
                if s.mode not in (1, 3) or s.gait_type != 1:
                    raise RuntimeError('mode/gait %s/%s' % (s.mode, s.gait_type))
                g = self.state.get('/navigation_guard/state')
                if g and time.monotonic() - g[0] < 0.5:
                    d = json.loads(g[1].data)
                    if str(d.get('state', '')).startswith('STOP'):
                        raise RuntimeError('guard ' + str(d.get('state')))

            def turn_to(self, target, preview=False):
                for i in range(args.max_pulses):
                    p = self.pose()
                    err = wrap(target - p[2])
                    if abs(err) <= math.radians(args.turn_tol_deg):
                        return True, i
                    if not preview:
                        self.check()
                    scan = self.read('/scan')
                    now = self.get_clock().now().nanoseconds * 1e-9
                    age = now - scan.header.stamp.sec - scan.header.stamp.nanosec*1e-9
                    if scan.header.frame_id != 'body' or not timestamp_fresh(age):
                        raise RuntimeError('scan timestamp %.3f' % age)
                    pts = [(r*math.cos(scan.angle_min + k*scan.angle_increment),
                            r*math.sin(scan.angle_min + k*scan.angle_increment))
                           for k, r in enumerate(scan.ranges)
                           if math.isfinite(r) and scan.range_min <= r <= scan.range_max]
                    self.persist.add(pts)
                    check_pts = self.persist.points() if len(self.persist.hist) >= 3 else pts
                    step = max(min(abs(err), math.radians(30)), math.radians(5))
                    sweep = err if preview else math.copysign(step, err)
                    if not check_pts or rotation_conflicts(check_pts, sweep, args.rotation_margin):
                        raise RuntimeError('rotation sweep conflict')
                    if preview:
                        return True, 0
                    dur = step / math.radians(34.0)
                    self.send(0, math.copysign(args.turn_speed, err))
                    self.spin(dur)
                    self.send(0, 0)
                    settled, _ = self.settle()
                    if not settled:
                        raise RuntimeError('turn did not settle within 4 s')
                return False, args.max_pulses

            def realign(self, dock, trace):
                """Return the settled chassis center to the entry axis before driving."""
                flag = Path('/ws/liofix/fine_adjust.flag')
                target = min(args.lat_tol, args.pos_tol / 2)
                for _ in range(5):
                    p = self.pose()
                    _, lat, yaw = relative(dock, p)
                    if abs(lat) <= target:
                        return p
                    if abs(lat) > .20:
                        raise RuntimeError(f'lateral correction error {lat:.3f} m exceeds 0.20 m')
                    if abs(yaw) > math.radians(30):
                        raise RuntimeError(
                            f'lateral correction heading error {math.degrees(yaw):.2f} deg '
                            f'exceeds 30 deg (lateral {lat:.3f} m)')
                    direction = -math.copysign(1, lat)
                    self.check()
                    scan = self.read('/scan')
                    stamp = scan.header.stamp
                    age = self.get_clock().now().nanoseconds * 1e-9 - stamp.sec - stamp.nanosec*1e-9
                    if scan.header.frame_id != 'body' or not timestamp_fresh(age):
                        raise RuntimeError('lateral scan frame or timestamp invalid')
                    side = [r for i, r in enumerate(scan.ranges)
                            if 30 <= direction*math.degrees(scan.angle_min+i*scan.angle_increment) <= 120
                            and math.isfinite(r) and scan.range_min <= r <= scan.range_max]
                    if not side or min(side) < 0.50:
                        raise RuntimeError('lateral clearance unavailable or insufficient')
                    with flag.open('x') as permit:
                        try:
                            permit.write('dock_sequence\n')
                            self.send(vy=0.25*direction)
                            self.spin(min(0.40, max(0.25, abs(lat)/0.40)))
                        finally:
                            self.send()
                            flag.unlink(missing_ok=True)
                    settled, p = self.settle()
                    _, residual, _ = relative(dock, p)
                    trace.append({'before_m': lat, 'after_m': residual, 'settled': settled})
                    if not settled:
                        raise RuntimeError('lateral adjustment did not settle')
                if abs(relative(dock, p)[1]) > target:
                    raise RuntimeError('lateral adjustment pulse budget exhausted')
                return p

        self.args = args
        self.node = Node_()

    def close(self):
        try:
            self.node.send(0, 0)
        except Exception:
            pass
        self.node.destroy_node()


def select_stage(node, dock, distances, args):
    current = node.pose()
    along, lateral, _ = relative(dock, current)
    # A stopped chassis already on the entry side can use its current
    # viewpoint. The entry gate still checks the full sweep before turning.
    for length in distances:
        if (0 < length <= args.reverse_max_travel and
                -args.reverse_max_travel <= along < -args.pos_tol and
                abs(lateral) <= args.lat_tol and
                math.hypot(along + length, lateral) <= 0.06):
            stage = (dock[0] - length * math.cos(dock[2]),
                     dock[1] - length * math.sin(dock[2]), dock[2])
            return stage, current[2], True
    from probe_goal_dirs import P
    from goal_admission import admissible, cell_cost
    planner = P()
    try:
        gm = planner.costmap()
        st = gm.metadata.update_time
        if not timestamp_fresh(node.get_clock().now().nanoseconds*1e-9-st.sec-st.nanosec*1e-9, 2):
            raise RuntimeError('approach costmap stale')
        for length in distances:
            if not 0 < length <= args.reverse_max_travel:
                continue
            x = dock[0] - length * math.cos(dock[2])
            y = dock[1] - length * math.sin(dock[2])
            dx, dy = x-current[0], y-current[1]
            heading = math.atan2(dy, dx) if math.hypot(dx, dy) > 0.06 else current[2]
            candidate_heading = heading
            for _ in range(3):
                bx, by = body_from_center(x, y, candidate_heading)
                cost = cell_cost(gm, bx, by)
                path = (planner.plan(bx, by, candidate_heading, arrival_heading=True)
                        if admissible(cost) else None)
                print('STAGE_CANDIDATE', round(length, 3),
                      round(math.degrees(candidate_heading), 1), cost, path, flush=True)
                if not path or path[1] >= 0.10:
                    break
                arrival = path[2]
                if abs(wrap(arrival - candidate_heading)) <= math.radians(20):
                    return (x, y, dock[2]), candidate_heading, False
                candidate_heading = arrival
        raise RuntimeError('no approach path to remaining staging positions')
    finally:
        planner.destroy_node()


def verify_entry(node, dock, args):
    """Evaluate the swept chassis at the stopped pose. Only measured rays clear unknowns."""
    import numpy as np
    import rclpy
    from rclpy.time import Time
    from nav2_msgs.srv import GetCostmap
    from probe_goal_dirs import yaw_of
    from robot_geometry import LENGTH, WIDTH
    maps = []
    for name in ('local', 'global'):
        cli = node.create_client(GetCostmap, f'/{name}_costmap/get_costmap')
        try:
            if not cli.wait_for_service(timeout_sec=2):
                raise RuntimeError(name + ' costmap unavailable')
            f = cli.call_async(GetCostmap.Request())
            rclpy.spin_until_future_complete(node, f, timeout_sec=2)
            if not f.done() or f.result() is None:
                raise RuntimeError(name + ' costmap timeout')
            cm = f.result().map
            st = cm.metadata.update_time
            if not timestamp_fresh(node.get_clock().now().nanoseconds*1e-9-st.sec-st.nanosec*1e-9, 2):
                raise RuntimeError(name + ' costmap stale')
            maps.append(cm)
        finally:
            node.destroy_client(cli)
    x,y,h = node.pose()
    step = min(cm.metadata.resolution for cm in maps)/2
    if not 0 < step <= .1:
        raise RuntimeError('invalid costmap resolution')
    margin = max(args.rotation_margin, args.sweep_margin)
    u,v = np.meshgrid(np.linspace(-LENGTH/2-margin,LENGTH/2+margin,math.ceil((LENGTH+2*margin)/step)+1),
                      np.linspace(-WIDTH/2-margin,WIDTH/2+margin,math.ceil((WIDTH+2*margin)/step)+1))
    poses = [(x,y,h+t*wrap(dock[2]-h)) for t in np.linspace(0,1,1+max(1,math.ceil(abs(wrap(dock[2]-h))/.04)))]
    poses.extend((x+t*(dock[0]-x),y+t*(dock[1]-y),dock[2]) for t in
                 np.linspace(0,1,1+max(1,math.ceil(math.hypot(dock[0]-x,dock[1]-y)/step))))
    points = np.concatenate([np.column_stack(((px+u*math.cos(a)-v*math.sin(a)).ravel(),
                                              (py+u*math.sin(a)+v*math.cos(a)).ravel())) for px,py,a in poses])
    points = np.unique(np.round(points,3),axis=0)
    X,Y = points.T
    unknown = np.zeros(len(X),dtype=bool)
    for cm in maps:
        tf = node.buf.lookup_transform(cm.header.frame_id,'map',Time()).transform
        a = yaw_of(tf.rotation)
        md = cm.metadata
        ix = np.floor((tf.translation.x+X*np.cos(a)-Y*np.sin(a)-md.origin.position.x)/md.resolution).astype(int)
        iy = np.floor((tf.translation.y+X*np.sin(a)+Y*np.cos(a)-md.origin.position.y)/md.resolution).astype(int)
        inside = (ix>=0)&(iy>=0)&(ix<md.size_x)&(iy<md.size_y)
        cost = np.full(len(X),255)
        cost[inside] = np.asarray(cm.data)[iy[inside]*md.size_x+ix[inside]]
        blocked = (cost==253)|(cost==254)
        if blocked.any():
            raise RuntimeError(f'occupied sweep at map {points[blocked][0].tolist()}')
        unknown |= cost==255
    # The stationary chassis itself occupies a directly verified volume.
    dx,dy=X-x,Y-y
    unknown &= ((abs(dx*np.cos(h)+dy*np.sin(h))>LENGTH/2)|
                (abs(-dx*np.sin(h)+dy*np.cos(h))>WIDTH/2))
    X,Y = X[unknown],Y[unknown]
    hits = np.zeros(len(X),dtype=int)
    end = time.monotonic()+2
    seen = set()
    while len(X) and time.monotonic()<end and np.any(hits<3):
        node.spin(.06)
        scan=node.read('/scan')
        st=scan.header.stamp
        key=(st.sec,st.nanosec)
        if key in seen or scan.header.frame_id!='body':
            continue
        if not timestamp_fresh(node.get_clock().now().nanoseconds*1e-9-st.sec-st.nanosec*1e-9):
            continue
        try:
            tf=node.buf.lookup_transform('map','body',Time.from_msg(st)).transform
        except Exception:
            continue
        seen.add(key)
        dx,dy=X-tf.translation.x,Y-tf.translation.y
        a=np.arctan2(dy,dx)-yaw_of(tf.rotation)
        i=np.rint((np.arctan2(np.sin(a),np.cos(a))-scan.angle_min)/scan.angle_increment).astype(int)
        valid=(i>=0)&(i<len(scan.ranges))
        r=np.asarray(scan.ranges)[np.clip(i,0,len(scan.ranges)-1)]
        hits+=valid & np.isfinite(r) & (r>=scan.range_min) & (r<=scan.range_max) & (r>np.hypot(dx,dy)+.15)
    if np.any(hits<3):
        i=np.flatnonzero(hits<3)[0]
        return f'unknown sweep at map ({X[i]:.3f},{Y[i]:.3f}), clear rays={hits[i]}, matched scans={len(seen)}'
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dock', nargs=3, type=float)
    ap.add_argument('--dock-file', default=None)
    ap.add_argument('--stage-distance', type=float, default=1.0)
    ap.add_argument('--approach-tree', default='/ws/config/nav_dock_approach.xml')
    ap.add_argument('--turn-speed', type=float, default=0.60)
    ap.add_argument('--turn-tol-deg', type=float, default=3.0)
    ap.add_argument('--max-pulses', type=int, default=8)
    ap.add_argument('--stage-tol', type=float, default=0.12)
    ap.add_argument('--reverse-max-travel', type=float, default=1.6)
    ap.add_argument('--skip-stage', action='store_true',
                    help='dog is already at the staging pose; go straight to turn+reverse')
    ap.add_argument('--lat-tol', type=float, default=0.05)
    ap.add_argument('--yaw-tol-deg', type=float, default=3.0)
    ap.add_argument('--pos-tol', type=float, default=0.06)
    ap.add_argument('--rotation-margin', type=float, default=0.05)
    ap.add_argument('--sweep-margin', type=float, default=0.05)
    ap.add_argument('--rear-extra', type=float, default=0.15)
    ap.add_argument('--step-speed', type=float, default=0.10)
    ap.add_argument('--forward', action='store_true', help='forward-in docking (nose first)')
    ap.add_argument('--align-only', action='store_true',
                    help='turn in place at a goal already within position tolerance')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--execute', action='store_true')
    args = ap.parse_args()
    if args.execute and args.dry_run:
        ap.error('choose one of --execute / --dry-run')
    if not args.execute:
        args.dry_run = True
    if args.dock:
        dock = (args.dock[0], args.dock[1], math.radians(args.dock[2]))
    elif args.dock_file:
        d = json.loads(Path(args.dock_file).read_text(encoding='utf-8'))
        v = d.get('dock') if isinstance(d, dict) else d
        dock = (float(v[0]), float(v[1]), float(v[2]))
    else:
        ap.error('need --dock or --dock-file')

    import rclpy
    rclpy.init()
    seq = None
    out = {'dock': list(dock), 'verdict': 'FAIL_INIT'}
    try:
        seq = Seq(args)
        seq.node.spin(1.0)
        p0 = seq.node.pose()
        s_sign = -1.0 if getattr(args, 'forward', False) else 1.0
        stage = (dock[0] + s_sign*args.stage_distance*math.cos(dock[2]),
                 dock[1] + s_sign*args.stage_distance*math.sin(dock[2]), dock[2])
        along, lat, yaw = relative(dock, p0)
        out.update(start=[round(v, 3) for v in p0],
                   stage=[round(v, 3) for v in stage],
                   along_m=round(along, 3), lateral_m=round(lat, 3),
                   yaw_err_deg=round(math.degrees(yaw), 2),
                   turn_deg=round(math.degrees(wrap(dock[2] - p0[2])), 1))
        print('PLAN', json.dumps(out, ensure_ascii=False), flush=True)
        if args.align_only:
            out['verdict'] = 'FAIL_ALIGN_ONLY'
            if math.hypot(along, lat) > args.pos_tol:
                raise RuntimeError('current center outside goal position tolerance')
            seq.node.turn_to(dock[2], preview=True)
            if args.dry_run:
                out['verdict'] = 'DRY_RUN_OK'
                return 0
            ok, pulses = seq.node.turn_to(dock[2])
            settled, final = seq.node.settle()
            along, lat, yaw = relative(dock, final)
            out.update(final_center=list(final), turn_pulses=pulses,
                       final_position_error_m=math.hypot(along, lat),
                       final_yaw_error_deg=math.degrees(yaw))
            if not ok or not settled or math.hypot(along, lat) > args.pos_tol or abs(yaw) > math.radians(args.yaw_tol_deg):
                raise RuntimeError('turn-only final pose outside tolerance or unsettled')
            out['verdict'] = 'PASS'
            return 0
        distances = [args.stage_distance+d for d in (0,.15,.30,.45)]
        if args.dry_run:
            if args.forward and not args.skip_stage:
                sys.path.insert(0, '/tmp')
                stage, heading, already_there = select_stage(seq.node, dock, distances, args)
                out.update(stage=list(stage), approach_heading_deg=math.degrees(heading),
                           already_at_stage=already_there)
                print('APPROACH_PREVIEW', out['stage'], out['approach_heading_deg'], flush=True)
            out['verdict'] = 'DRY_RUN_OK'
            return 0

        if args.skip_stage:
            print('SKIP_STAGE: using current pose', flush=True)
            out['stage_err_m'] = 0.0
        else:
            # Pass the chassis center. n2 converts it to the body origin once.
            sys.path.insert(0, '/tmp')
            out['verdict'] = 'FAIL_STAGE'
            for attempt in range(2):
                approach_yaw = dock[2]
                if args.forward:
                    stage, approach_yaw, already_there = select_stage(seq.node, dock, distances, args)
                    used = math.dist(stage[:2], dock[:2])
                    distances = [d for d in distances if d > used+.01]
                    out['stage'] = list(stage)
                    if already_there:
                        out.setdefault('stage_attempts', []).append(
                            {'center': stage, 'already_at_stage': True})
                        print('ALREADY_AT_STAGE', stage, flush=True)
                        if attempt == 0 and distances:
                            settled, _ = seq.node.settle()
                            if not settled:
                                raise RuntimeError('stage did not settle')
                            issue = verify_entry(seq.node, dock, args)
                            if issue:
                                out['observation_retry'] = issue
                                print('OBSERVE_FROM_NEXT_STAGE', issue, flush=True)
                                continue
                        break
                stage_cmd = [sys.executable, '/tmp/n2_execute_v2.py',
                             '--goal', str(stage[0]), str(stage[1]), str(math.degrees(approach_yaw)),
                             '--goal-reference', 'center', '--position-only',
                             '--approach-tolerance', '0.06', '--accept-tolerance', '0.10',
                             '--viz-goal', str(dock[0]), str(dock[1]), str(math.degrees(dock[2])),
                             '--behavior-tree', args.approach_tree,
                             '--max-recoveries', '1' if args.forward else '0', '--timeout', '90']
                cancel_path = os.environ.get('GO2_GOAL_CANCEL')
                if cancel_path and Path(cancel_path).exists():
                    raise RuntimeError('goal replaced')
                if args.forward:
                    stage_cmd.append('--report-stage-block')
                print('STAGE_CMD', ' '.join(stage_cmd), flush=True)
                started = time.time()
                bag = f'/ws/liofix/stage_evidence_{time.time_ns()}'
                recorder = subprocess.Popen(['ros2','bag','record','-o',bag,
                    '/local_costmap/costmap_raw','/local_costmap/published_footprint',
                    '/scan','/tf','/tf_static','/lookahead_collision_arc','/rosout',
                    '/cmd_vel','/cmd_vel_safe','/navigation_guard/state','/plan'],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                try:
                    with tempfile.TemporaryFile(mode='w+', encoding='utf-8') as log:
                        with subprocess.Popen(stage_cmd, stdout=log, stderr=subprocess.STDOUT) as child:
                            try:
                                while child.poll() is None:
                                    seq.node.spin(0.05)
                            finally:
                                if child.poll() is None:
                                    child.terminate()
                        log.seek(0)
                        r = subprocess.CompletedProcess(stage_cmd, child.returncode, log.read(), '')
                finally:
                    if recorder.poll() is None:
                        recorder.send_signal(signal.SIGINT)
                        try:
                            recorder.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            recorder.terminate()
                            recorder.wait(timeout=3)
                out.setdefault('stage_attempts', []).append({'center':stage, 'rc':r.returncode,
                    'bag':bag if Path(bag,'metadata.yaml').exists() else None})
                print(r.stdout[-1500:], r.stderr[-800:], flush=True)
                if not r.returncode:
                    if args.forward and attempt == 0:
                        settled, _ = seq.node.settle()
                        if not settled:
                            raise RuntimeError('stage did not settle')
                        issue = verify_entry(seq.node, dock, args)
                        if issue and distances:
                            out['observation_retry'] = issue
                            print('OBSERVE_FROM_NEXT_STAGE', issue, flush=True)
                            continue
                    break
                result_file = Path('/ws/liofix/n2_run_v2.json')
                result = (json.loads(result_file.read_text()) if result_file.exists()
                          and result_file.stat().st_mtime >= started else {})
                controller_block = (result.get('controller_collision_abort') and
                                    result.get('verdict') == 'FAIL_STATUS_6')
                guard_block = (result.get('status') == 5 and
                               result.get('verdict') == 'FAIL_RECOVERY_STAGE_GUARD_COLLISION')
                if not (args.forward and attempt == 0 and result.get('settled') and
                        (controller_block or guard_block)):
                    raise RuntimeError(f'stage executor failed (exit {r.returncode})')
                settled, _ = seq.node.settle()
                if not settled:
                    raise RuntimeError('cannot retry stage before settling')
                seq.node.check()
            seq.node.spin(0.5)
            p1 = seq.node.pose()
            s_along, s_lat, s_yaw = relative(stage, p1)
            out['stage_along_m'] = round(s_along, 3)
            out['stage_lateral_m'] = round(s_lat, 3)
            # 检查在库位轴线上的投影误差，纵向偏差交给转向/倒车段处理。
            err = max(abs(s_lat), abs(s_along))
            out['stage_err_m'] = round(err, 3)
            if err > args.stage_tol:
                raise RuntimeError('stage not reached %.2f m (along %.2f lat %.2f)'
                                   % (err, s_along, s_lat))

        if args.forward:
            sys.path.insert(0, '/tmp')
            out['verdict'] = 'FAIL_ENTRY_CHECK'
            settled, _ = seq.node.settle()
            if not settled:
                raise RuntimeError('cannot verify entry before settling')
            issue = verify_entry(seq.node, dock, args)
            if issue:
                raise RuntimeError(issue)
        out['verdict'] = 'FAIL_TURN'
        ok, pulses = seq.node.turn_to(dock[2])
        out['turn_pulses'] = pulses
        if not ok:
            raise RuntimeError('turn not converged')
        p2 = seq.node.pose()
        a2, l2, y2 = relative(dock, p2)
        out.update(after_turn=[round(v, 3) for v in p2],
                   after_turn_lateral_m=round(l2, 3),
                   after_turn_yaw_err_deg=round(math.degrees(y2), 2))
        if args.forward and not forward_axis_ok(a2, l2, y2, args.lat_tol):
            out['verdict'] = 'FAIL_AXIS_ALIGNMENT'
            out['axis_corrections_m'] = []
            p2 = seq.node.realign(dock, out['axis_corrections_m'])
            a2, l2, y2 = relative(dock, p2)
            out['after_axis_center'] = list(p2)
            if not forward_axis_ok(a2, l2, y2, args.lat_tol):
                raise RuntimeError('projected forward entry exceeds lateral tolerance')
        if abs(l2) > args.lat_tol or abs(y2) > math.radians(args.yaw_tol_deg):
            raise RuntimeError('after-turn misaligned lat=%.3f m yaw=%.1f deg'
                               % (l2, math.degrees(y2)))

        if args.forward:
            out['verdict'] = 'FAIL_ENTRY_CHECK'
            issue = verify_entry(seq.node, dock, args)
            if issue:
                raise RuntimeError(issue)

        rev_cmd = [sys.executable, '/ws/scripts/dock_executor.py',
                   '--dock', str(dock[0]), str(dock[1]), str(math.degrees(dock[2])),
                   '--max-travel', str(args.reverse_max_travel),
                   '--lat-tol', str(args.lat_tol),
                   '--yaw-tol-deg', str(args.yaw_tol_deg),
                   '--pos-tol', str(args.pos_tol),
                   '--sweep-margin', str(args.sweep_margin),
                   '--rear-extra', str(args.rear_extra),
                   '--step-speed', str(args.step_speed),
                   '--execute'] + (['--forward'] if getattr(args, 'forward', False) else [])
        print('REVERSE_CMD', ' '.join(rev_cmd), flush=True)
        r = subprocess.run(rev_cmd, capture_output=True, text=True)
        print(r.stdout[-1500:], r.stderr[-800:], flush=True)
        out['reverse_rc'] = r.returncode
        out['verdict'] = 'PASS' if r.returncode == 0 else 'FAIL_REVERSE'
        return 0 if r.returncode == 0 else 1
    except Exception as exc:
        out['error'] = str(exc)
        print('ERROR', exc, flush=True)
        return 1
    finally:
        if seq is not None:
            seq.close()
        Path('/ws/liofix/dock_sequence_result.json').write_text(
            json.dumps(out, ensure_ascii=False, indent=2), encoding='utf-8')
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
