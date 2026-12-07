"""Shared planar chassis geometry. No ROS dependency; body remains the LIO IMU frame."""
import json
import math
from pathlib import Path

GEOMETRY = json.loads(Path(__file__).with_suffix('.json').read_text(encoding='utf-8'))
CX, CY = GEOMETRY['center_x_m'], GEOMETRY['center_y_m']
LENGTH, WIDTH = GEOMETRY['length_m'], GEOMETRY['width_m']
PADDING = GEOMETRY['padding_m']
XMIN, XMAX = CX-LENGTH/2, CX+LENGTH/2
YMIN, YMAX = CY-WIDTH/2, CY+WIDTH/2

def footprint():
    return [[XMAX,YMAX],[XMAX,YMIN],[XMIN,YMIN],[XMIN,YMAX]]

def center_from_body(x, y, yaw):
    return x+math.cos(yaw)*CX-math.sin(yaw)*CY, y+math.sin(yaw)*CX+math.cos(yaw)*CY

def body_from_center(x, y, yaw):
    dx,dy = center_from_body(0,0,yaw)
    return x-dx,y-dy

def clearance(x, y, margin=0):
    """Euclidean distance to an axis-aligned rectangle (zero inside)."""
    return math.hypot(max(XMIN-margin-x,0,x-XMAX-margin), max(YMIN-margin-y,0,y-YMAX-margin))

def rotation_conflicts(points, angle, margin=0.05):
    """Sample rotation about current body origin; caller must also budget drift.

    Inflate for interpolation error between samples. This is not a guarantee
    against unobserved obstacles, motion drift, or an inaccurate chassis model.
    """
    steps=max(1,math.ceil(abs(angle)/0.025))
    radius=max(math.hypot(x,y) for x,y in footprint())
    envelope=margin+radius*abs(angle)/steps/2
    for i in range(steps+1):
        a=angle*i/steps;c,s=math.cos(a),math.sin(a)
        for x,y in points:
            if clearance(c*x+s*y,-s*x+c*y,envelope)==0:
                return True
    return False
