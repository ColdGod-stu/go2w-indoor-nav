#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""受阻恢复逻辑（纯逻辑 + 少量 ROS 适配），按用户 2026-11-14 规则：

  1) 检测到"前方受阻且已停住" → 先停车、不再前进；
  2) 检查周围环境（仅狗周围 2 m）：
     - 静态稳定障碍 → 认为安全 → **倒退 1 m** → 重新规划；
     - 动态障碍（人/车等移动物）→ **原地等待**，直到周围稳定；
       等 10 s 仍不稳定 → **上报用户**，保持停车；
  3) 倒车安全：后方净空不足 1.2 m 不倒；倒车过程中后方 <0.45 m 立即停。

本文件只做"判定/状态机"，不直接发速度；执行器负责发 /cmd_vel_manual 与重规划。
设计成纯函数 + 小类，便于合成数据离线自测（见 selftest()）。
"""
import math
from collections import defaultdict
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts'/'tools'))
from robot_geometry import XMIN, WIDTH, PADDING

STATIC, DYNAMIC, UNKNOWN = 'STATIC', 'DYNAMIC', 'UNKNOWN'
DYNAMIC_RANGE_M = 2.0


class PersistentScan(object):
    """5-frame / 3-hit occupancy filter in the body frame (0.05 m cells).

    A single-frame return (reflection, a leg, a passer-by) does not block.
    A cell must be seen in at least `min_hits` of the last `frames` scans.
    """
    def __init__(self, frames=5, min_hits=3, cell=0.05):
        self.frames = frames
        self.min_hits = min_hits
        self.cell = cell
        self.hist = []

    def add(self, pts):
        cells = set((int(math.floor(x / self.cell)), int(math.floor(y / self.cell))) for x, y in pts)
        self.hist.append(cells)
        self.hist = self.hist[-self.frames:]

    def points(self):
        if not self.hist:
            return []
        need = min(self.min_hits, len(self.hist))
        counts = defaultdict(int)
        for cells in self.hist:
            for c in cells:
                counts[c] += 1
        return [(ix * self.cell, iy * self.cell) for (ix, iy), n in counts.items() if n >= need]


class SpatialChangeDetector:
    """Stationary inspection: accumulated spatial background, not ray differences.

    New coherent occupancy is treated as possible dynamics until it clears.
    This does not distinguish people from a newly placed static object.
    """
    def __init__(self):
        self.background=defaultdict(list)
        self.started=None
        self.frames=0
        self.candidate_since=None
        self.last_diag=(0,0)

    def update(self,now,ranges,angle_min,angle_inc):
        if angle_inc<=0 or not ranges:return UNKNOWN
        if self.started is None:self.started=now
        pts=[]
        for i,r in enumerate(ranges):
            if _finite(r) and .50<=r<=DYNAMIC_RANGE_M:
                a=angle_min+i*angle_inc
                pts.append((r*math.cos(a),r*math.sin(a)))
        if len(pts)<6:return UNKNOWN
        self.frames+=1
        if now-self.started<2.0 or self.frames<8:
            for x,y in pts:
                key=(math.floor(x/.1),math.floor(y/.1))
                # A finite grid bounds memory while retaining background support.
                cell=self.background[key]
                if len(cell)<20:cell.append((x,y))
            return UNKNOWN
        novel=[]
        for x,y in pts:
            ix,iy=math.floor(x/.1),math.floor(y/.1)
            matched=any((x-px)**2+(y-py)**2<=.15**2 for dx in range(-2,3) for dy in range(-2,3) for px,py in self.background.get((ix+dx,iy+dy),()))
            if not matched:novel.append((x,y))
        cells=defaultdict(int)
        for x,y in novel:cells[(math.floor(x/.15),math.floor(y/.15))]+=1
        largest=0;seen=set()
        for key in cells:
            if key in seen:continue
            todo=[key];seen.add(key);count=0;occupied=0
            while todo:
                cx,cy=todo.pop();count+=cells[(cx,cy)];occupied+=1
                for dx in (-1,0,1):
                    for dy in (-1,0,1):
                        other=(cx+dx,cy+dy)
                        if other in cells and other not in seen:seen.add(other);todo.append(other)
            if occupied>=3:largest=max(largest,count)
        self.last_diag=(len(novel),largest)
        if largest>=6:
            if self.candidate_since is None:self.candidate_since=now
            return DYNAMIC if now-self.candidate_since>=.20 else UNKNOWN
        self.candidate_since=None
        return STATIC

def navigation_stalled(history, window=6.0):
    """Samples are (monotonic time, x, y, yaw degrees, goal distance).

    Detours and heading alignment are progress even when goal distance grows.
    The caller retains an independent overall deadline.
    """
    if len(history)<2 or history[-1][0]-history[0][0]<window:
        return False
    first=history[0]
    translation=max(math.hypot(h[1]-first[1],h[2]-first[2]) for h in history)
    rotation=max(abs((h[3]-first[3]+180)%360-180) for h in history)
    improvement=first[4]-min(h[4] for h in history)
    return translation<0.05 and rotation<5.0 and improvement<0.05

# 参数（可按现场调）
INSPECT_S = 4.0         # 停车后观察窗口上限（2026-11-22：10 s -> 4 s，实测 10 s 内多数判不出静态/动态）
EARLY_STATIC_S = 2.0     # 连续这么久无动态即可判静态，提前倒车
CHANGE_M = 0.15          # 单束距离变化 > 15 cm 视为"有变化"
MIN_CHANGED_BEAMS = 8    # 一帧内变化束数 >= 8 视为"有动态物体"
DYNAMIC_HOLD_S = INSPECT_S    # 动态等待上限
STABLE_CONFIRM_S = 2.0   # 连续稳定多久算"环境稳定"
BACKUP_M = 1.0           # 倒退距离
BACKUP_SPEED = 0.10      # 倒退速度 m/s（取桥限速上限；实测 0.06 有效速度过慢）
REAR_REQUIRED_M = BACKUP_M + 0.50  # Tail clearance, including full reverse travel and reserve.
REAR_ABORT_M = 0.45      # 倒车中后方净空下限


def _finite(r):
    return r is not None and math.isfinite(r) and r > 0.0


def front_min_range(ranges, angle_min, angle_inc, half_deg=50.0):
    """前方 ±half_deg 扇区内最近障碍距离；无有效点返回 inf。"""
    half = math.radians(half_deg)
    best = float('inf')
    for i, r in enumerate(ranges):
        if not _finite(r):
            continue
        a = angle_min + i * angle_inc
        if abs(a) <= half and r < best:
            best = r
    return best


def _median(vals):
    v = sorted(vals)
    return v[len(v) // 2]


def front_depth_dynamic(history, change_m=0.20, max_range=DYNAMIC_RANGE_M):
    """history: [(t, 前方最近距离), ...]。返回 True=有动态（单调接近/远离）。

    2026-11-14 现场数据：近距自回波会让最近距离在 0.36/0.59 间方波式跳变，
    但**不是单调趋势**；真正的行人/车是"持续接近或持续远离"。
    判据：把窗口按时间分 3 段，取中位数 m1,m2,m3；只有当
    (m1>m2>m3 或 m1<m2<m3) 且 |m1-m3| > change_m 才判动态。
    """
    pts = [(t, v) for t, v in history if v is not None and math.isfinite(v) and 0 < v <= max_range]
    if len(pts) < 6:
        return False
    t0, t1 = pts[0][0], pts[-1][0]
    span = t1 - t0
    if span <= 0.3:
        return False
    bins = [[], [], []]
    for t, v in pts:
        k = min(2, int((t - t0) / span * 3))
        bins[k].append(v)
    if any(len(b) < 2 for b in bins):
        return False
    m = [_median(b) for b in bins]
    total = abs(m[0] - m[2])
    # 允许中位数相等（慢速移动时会相等），但不能是"来回跳"
    mono_down = m[0] >= m[1] >= m[2]
    mono_up = m[0] <= m[1] <= m[2]
    if abs(m[0] - m[2]) <= change_m:
        return False
    # 排除方波（两个水平值反复跳）：首末段必须同向
    return (mono_down or mono_up) and (m[0] != m[2])


def scan_changed_indices(prev, cur, change_m=0.20, max_range=DYNAMIC_RANGE_M, min_valid=0.50):
    """两帧 LaserScan：返回"明显变化且不是近距自回波"的束索引。

    min_valid=0.5：排除 <0.5 m 的近距自回波/盲区（实测会在 0.36/0.59 之间方波跳）。
    """
    if prev is None or cur is None or len(prev) != len(cur):
        return []
    out = []
    for i, (a, b) in enumerate(zip(prev, cur)):
        if not (_finite(a) and _finite(b)):
            continue
        if min(a, b) < min_valid:      # 近距自回波，忽略
            continue
        if min(a, b) > max_range:
            continue
        if abs(a - b) > change_m:
            out.append(i)
    return out


def scan_changed_beams(prev, cur, change_m=CHANGE_M, max_range=DYNAMIC_RANGE_M):
    return len(scan_changed_indices(prev, cur, change_m, max_range))


def max_contiguous_run(indices, max_gap=1):
    if not indices:
        return 0
    best = run = 1
    for a, b in zip(indices, indices[1:]):
        if b - a <= 1 + max_gap:
            run += 1
            best = max(best, run)
        else:
            run = 1
    return best


def classify(prev_ranges, cur_ranges, min_changed=6, min_run=4):
    """经过型动态：连续弧段（>0.5 m 的回波）明显变化 >=4 束 且总变化>=6。"""
    idx = scan_changed_indices(prev_ranges, cur_ranges)
    if len(idx) < min_changed:
        return STATIC
    return DYNAMIC if max_contiguous_run(idx) >= min_run else STATIC


def rear_min_range(ranges, angle_min, angle_inc, rear_half_deg=60.0, extra=0.08):
    """Net clearance behind the padded tail in a rearward corridor.

    Historical function name retained for callers. No supporting rear return
    is unknown, so return zero rather than granting reverse on infinity.
    `extra` is the lateral padding added to the actual body half-width.
    """
    half = math.radians(rear_half_deg)
    best = float('inf')
    for i, r in enumerate(ranges):
        if not _finite(r):
            continue
        a = angle_min + i * angle_inc
        # 与 pi 的最短角差
        d = min(abs(a - math.pi), abs(a + math.pi))
        if d <= half:
            x,y=r*math.cos(a),r*math.sin(a)
            if abs(y)<=WIDTH/2+PADDING+extra:
                best=min(best,max(0.,XMIN-PADDING-x))
    return best if math.isfinite(best) else 0.


class BlockedRecovery(object):
    """受阻恢复状态机（由执行器驱动）。

    用法：
        rec = BlockedRecovery()
        rec.on_blocked(now)              # 检测到受阻
        for each scan:
            decision = rec.on_scan(now, ranges)   # 返回 None/STATIC/DYNAMIC/TIMEOUT
    之后执行器按 decision 执行"倒退+重规划"或"等待/上报"。
    """

    def __init__(self, now):
        self.t_block = now
        self.prev = None
        self.dynamic_since = None
        self.stable_since = None
        self.saw_dynamic = False
        self.last_diag = (0, 0)   # (changed_beams, max_contiguous_run)
        self.front_hist = []
        self._prev_for_arc = None
        self.last_reason = None
        self.state = 'INSPECT'
        self.spatial = SpatialChangeDetector()
        self.inspection_pose = None

    def on_scan(self, now, ranges, angle_min=0.0, angle_inc=0.0, pose=None):
        if self.state == 'DONE':
            return None
        if pose is not None:
            if self.inspection_pose is not None:
                p=self.inspection_pose
                if math.hypot(pose[0]-p[0],pose[1]-p[1])>.03 or abs((pose[2]-p[2]+180)%360-180)>2:
                    self.spatial=SpatialChangeDetector()
                    self.stable_since=None
                    self.inspection_pose=pose
            else:self.inspection_pose=pose
        kind=self.spatial.update(now,ranges,angle_min,angle_inc)
        self.last_diag=self.spatial.last_diag
        self.last_reason='spatial_change' if kind==DYNAMIC else ('insufficient_evidence' if kind==UNKNOWN else None)
        elapsed = now - self.t_block
        if kind==UNKNOWN:
            self.stable_since=None
            if elapsed>=INSPECT_S:
                self.state='DONE'
                return 'TIMEOUT'
            return None

        if self.state == 'INSPECT':
            if kind == DYNAMIC:
                # 观察窗内只要出现过动态证据，就按"可能动态"处理
                self.saw_dynamic = True
            if self.saw_dynamic and elapsed >= 1.0:
                # 已确认动态：立即转入等待（不必耗满观察窗）
                self.state = 'WAIT_DYNAMIC'
                self.dynamic_since = now
                self.stable_since = None
                return DYNAMIC
            if self.stable_since is None:self.stable_since=now
            if not self.saw_dynamic and now-self.stable_since>=EARLY_STATIC_S:
                self.state='DONE'
                return STATIC
            if elapsed>=INSPECT_S:
                self.state='DONE'
                return 'TIMEOUT'
            return None

        if self.state == 'WAIT_DYNAMIC':
            if elapsed > DYNAMIC_HOLD_S:
                self.state = 'DONE'
                return 'TIMEOUT'
            if kind == STATIC:
                if self.stable_since is None:
                    self.stable_since = now
                elif now - self.stable_since >= STABLE_CONFIRM_S:
                    self.state = 'DONE'
                    return 'CLEARED'
            else:
                self.stable_since = None
            return DYNAMIC
        return None
