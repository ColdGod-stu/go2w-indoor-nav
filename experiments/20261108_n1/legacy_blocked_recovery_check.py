#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""blocked_recovery.py 的离线自测（合成扫描，无 ROS）。"""
import math
import sys
import os

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from blocked_recovery import (BlockedRecovery, classify, scan_changed_beams, front_min_range,
                              EARLY_STATIC_S,
                              front_depth_dynamic, rear_min_range, STATIC, DYNAMIC,
                              INSPECT_S, STABLE_CONFIRM_S, DYNAMIC_HOLD_S)

ok_all = True


def check(name, cond, detail=''):
    global ok_all
    ok_all &= bool(cond)
    print('  %-42s %s %s' % (name, 'PASS' if cond else 'FAIL', detail))


N = 360
AMIN = -math.pi
AINC = 2 * math.pi / N


def scan(front=None, rear=None, base=5.0):
    r = [base] * N
    if front is not None:
        for i in range(N):
            a = AMIN + i * AINC
            if abs(a) < math.radians(30):
                r[i] = front
    if rear is not None:
        for i in range(N):
            a = AMIN + i * AINC
            if abs(abs(a) - math.pi) < math.radians(60):
                r[i] = rear
    return r


print('=== 1) 静态 vs 动态判别 ===')
s1 = scan(front=0.6)
s2 = scan(front=0.6)          # 完全静止
check('静止两帧 -> 无变化', scan_changed_beams(s1, s2) == 0)
check('静止两帧 -> STATIC', classify(s1, s2) == STATIC)

# 行人横穿：正前方 1.5m 处，一部分束从 5m 变 1.5m 再变 5m
p1 = scan(base=5.0)
p2 = list(p1)
for i in range(N):
    a = AMIN + i * AINC
    if math.radians(10) < a < math.radians(70):
        p2[i] = 1.5
check('行人进入 -> DYNAMIC', classify(p1, p2) == DYNAMIC,
      'changed=%d' % scan_changed_beams(p1, p2))

print('=== 2) 后向净空 ===')
check('后方 0.9m 障碍 -> 净空<=1.2', rear_min_range(scan(rear=0.9), AMIN, AINC) <= 1.2)
check('后方 2.0m -> 净空>1.2', rear_min_range(scan(rear=2.0), AMIN, AINC) > 1.2)
check('后方无障碍(5m) -> >1.2', rear_min_range(scan(), AMIN, AINC) > 1.2)

print('=== 3) 状态机：静态障碍 ===')
rec = BlockedRecovery(0.0)
t = 0.0
res = []
r = scan(front=0.6)
for _ in range(60):
    t += 0.1
    d = rec.on_scan(t, r if t < INSPECT_S else scan(front=0.6), AMIN, AINC)
    if d:
        res.append((round(t, 1), d))
check('静态：最终返回 STATIC', res and res[0][1] == STATIC, str(res))
check('静态：在 EARLY_STATIC_S 后判定', res and res[0][0] >= 2.0, str(res))

print('=== 4) 状态机：动态 -> 稳定 ===')
rec = BlockedRecovery(0.0)
t = 0.0
prev = scan()
seq = []
for _ in range(80):
    t += 0.1
    if t < 3.0:
        cur = scan(base=1.9)
        d = rec.on_scan(t, cur, AMIN, AINC)
        prev = cur
    elif t < 5.0:
        cur = scan(front=1.0,base=1.9)
        d = rec.on_scan(t, cur, AMIN, AINC)
    else:
        cur = scan(base=1.9)
        d = rec.on_scan(t, cur, AMIN, AINC)
        prev = cur
    if d:
        seq.append((round(t, 1), d))
check('动态->稳定：出现 DYNAMIC', any(s[1] == DYNAMIC for s in seq), str(seq))
check('动态->稳定：最终 CLEARED', any(s[1] == 'CLEARED' for s in seq), str(seq))

print('=== 5) 状态机：动态持续 -> TIMEOUT ===')
rec = BlockedRecovery(0.0)
t = 0.0
prev = scan()
final = None
k = 0
for _ in range(int((DYNAMIC_HOLD_S + 3) / 0.1)):
    t += 0.1
    k += 1
    # Repeated movement stays inside the configured 2m inspection zone.
    cur = scan(base=1.9) if t < 3.0 else scan(front=1.0 if k % 2 else 1.7, base=1.9)
    d = rec.on_scan(t, cur, AMIN, AINC)
    prev = cur
    if d:
        final = (round(t, 1), d)
check('持续动态：最终 TIMEOUT', final is not None and final[1] == 'TIMEOUT', str(final))


print('=== 6) 前方最近距离稳定性 ===')
seq = lambda vals: [(i * 0.2, v) for i, v in enumerate(vals)]
check('静态方块(0.6m 方波 0.36/0.59)：非动态',
      not front_depth_dynamic(seq([0.59, 0.59, 0.36, 0.36, 0.36, 0.36, 0.59, 0.59, 0.59])))
check('稳定 0.6m：非动态', not front_depth_dynamic(seq([0.60] * 12)))
check('行人进入(3.0->1.5 单调)：判动态',
      front_depth_dynamic(seq([3.0, 2.8, 2.0, 1.9, 1.8, 1.7, 1.6, 1.5, 1.4])))
check('行人离开(1.5->3.0 单调)：判动态',
      front_depth_dynamic(seq([1.2, 1.3, 1.4, 1.5, 1.6, 1.8, 2.0, 2.5, 3.0])))

print('\n===== 总体：%s =====' % ('全部通过' if ok_all else '有失败'))
sys.exit(0 if ok_all else 1)
