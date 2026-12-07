"""Command envelope checks; calibrated limits supplied explicitly by caller.

No ROS dependency. A clear result means observed returns do not conflict,
never that unobserved/occluded space is guaranteed clear.
"""
import math
from robot_geometry import clearance, footprint

def arc_pose(v,w,t):
    if abs(w)<1e-6:return v*t,0.,w*t
    return v/w*math.sin(w*t),v/w*(1-math.cos(w*t)),w*t

def sweep_collision(points,v,w,horizon,margin):
    radius=max(math.hypot(x,y) for x,y in footprint())
    # At most 1cm boundary travel per sample, include half-step inflation.
    speed=abs(v)+radius*abs(w)
    steps=max(1,math.ceil(speed*horizon/.01))
    extra=speed*horizon/steps/2
    for i in range(steps+1):
        px,py,a=arc_pose(v,w,horizon*i/steps);c,s=math.cos(a),math.sin(a)
        for x,y in points:
            dx,dy=x-px,y-py
            if clearance(c*dx+s*dy,-s*dx+c*dy,margin+extra)==0:return True
    return False

def assess(points,v,w,*,stop_horizon,slow_horizon,margin,slow_speed,allow_reverse=False):
    # 受控倒车通道：默认仍禁止负速度；仅恢复流程显式允许（由执行器+后方净空双重把关）
    if v<0 and not allow_reverse:
        return 'STOP_REVERSE',0.
    if not all(math.isfinite(x) for x in [v,w,stop_horizon,slow_horizon,margin,slow_speed]):return 'STOP_INVALID',0.
    if not points:return 'STOP_NO_RETURNS',0.
    if sweep_collision(points,v,w,stop_horizon,margin):return 'STOP_COLLISION',0.
    if v>slow_speed and sweep_collision(points,v,w,slow_horizon,margin):return 'SLOW',slow_speed/v
    return 'CLEAR',1.
