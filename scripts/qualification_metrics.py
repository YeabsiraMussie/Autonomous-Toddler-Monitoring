"""Geometry and timestamp matching shared by the monitor and qualification tools."""
import math
from bisect import bisect_left


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def local_xy(x, y, heading):
    c, s = math.cos(heading), math.sin(heading)
    return c*x+s*y, -s*x+c*y


def interpolate_pose(ticks, values, stamp, max_gap=.20):
    index = bisect_left(ticks, stamp)
    if index < len(ticks) and ticks[index] == stamp:
        return values[index]
    if index == 0 or index == len(ticks) or ticks[index]-ticks[index-1] > max_gap:
        return None
    ratio = (stamp-ticks[index-1])/(ticks[index]-ticks[index-1])
    a, b = values[index-1], values[index]
    return tuple(x+(wrap(y-x) if i == 2 else y-x)*ratio
                 for i, (x, y) in enumerate(zip(a, b)))
