"""Independent docking and obstacle-stop decisions. No actuator access."""
import math
from typing import NamedTuple


class Decision(NamedTuple):
    state: str
    vx: float = 0.0


def reverse_dock(goal, pose, *, stopped, brake_distance, position_tolerance,
                 lateral_tolerance, yaw_tolerance, cruise_speed, creep_speed):
    """Poses are chassis centers in map. brake_distance uses measured reverse speed."""
    values = (*goal, *pose, brake_distance, position_tolerance, lateral_tolerance,
              yaw_tolerance, cruise_speed, creep_speed)
    if (not all(math.isfinite(v) for v in values) or brake_distance < 0
            or min(position_tolerance, lateral_tolerance, yaw_tolerance, creep_speed) <= 0
            or cruise_speed < creep_speed):
        return Decision('INVALID_INPUT')
    dx, dy = pose[0]-goal[0], pose[1]-goal[1]
    c, s = math.cos(goal[2]), math.sin(goal[2])
    along, lateral = c*dx+s*dy, -s*dx+c*dy
    yaw = math.atan2(math.sin(pose[2]-goal[2]), math.cos(pose[2]-goal[2]))
    if abs(lateral) > lateral_tolerance or abs(yaw) > yaw_tolerance or along < -position_tolerance:
        return Decision('REAPPROACH' if stopped else 'HOLD_ZERO')
    if stopped and abs(along) <= position_tolerance:
        return Decision('DOCKED')
    if along <= 0:
        return Decision('HOLD_ZERO')
    speed = creep_speed if along <= brake_distance + position_tolerance else cruise_speed
    return Decision('REVERSE_DOCK', -speed)


def obstacle_stop(*, stopped, elapsed_wait, wait_limit, obstacle,
                  original_route_valid, rear_clear, retreat_complete=False):
    """Caller starts the wait clock after stopping and latches the retreat phase."""
    if not stopped or not math.isfinite(elapsed_wait) or not math.isfinite(wait_limit) or elapsed_wait < 0 or wait_limit <= 0:
        return Decision('HOLD_ZERO')
    if retreat_complete:
        return Decision('REPLAN')
    if obstacle == 'CLEAR':
        return Decision('RESUME_ORIGINAL' if original_route_valid else 'REPLAN')
    if obstacle == 'BLOCKED' and elapsed_wait >= wait_limit and rear_clear:
        return Decision('REQUEST_RETREAT')
    return Decision('HOLD_ZERO')
