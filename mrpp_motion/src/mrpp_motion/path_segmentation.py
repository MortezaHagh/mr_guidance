#!/bin/env python3

from collections import namedtuple
from math import atan2, sin, cos, tan, pi, hypot
from typing import List, Union

Waypoint = namedtuple('Waypoint', ['x', 'y', 't'])
LineSegment = namedtuple('LineSegment', ['x0', 'y0', 'x1', 'y1', 'finish_t'])
ArcSegment = namedtuple('ArcSegment', ['r', 'cx', 'cy', 'a0', 'a1', 'finish_t'])
WaitSegment = namedtuple('WaitSegment', ['finish_t'])
PureRotationSegment = namedtuple('PureRotationSegment', ['finish_t'])
PathSegment = Union[LineSegment, ArcSegment]

# Breaks a discrete p into segments of lines and arcs.
#
# Arguments:
# - p: path; a list of waypoints, where each waypoint has members of x, y, t.
# - turning_radius: used to generate arcs
#
# Returns:
# a list of PathSegments (See above for definition)
#
def segment_path(p: List[Waypoint], turning_radius: float) -> List[PathSegment]:
    segments = []
    for i in range(len(p)):
        segments.append(joint_segment(p, i, turning_radius))
        if i+1 < len(p):
            segments.append(connecting_segment(p, i, i+1, turning_radius))
    segments = list(filter(lambda s: s, segments))  # remove 'None's
    return segments

def joint_segment(p, i, r):
    if i == 0:
        return None  # no joint at the starting point
    if i == len(p) - 1:
        return None  # no joint at the final point -- TODO: add final rotation as pure rotation.
    if arrival_heading(p, i) == departion_heading(p, i):
        return None  # straight path, no joint
    # calculate arc:
    a0, a1 = arrival_heading(p, i), departion_heading(p, i)
    if abs(a1 - a0) > pi:
        if a1 < a0:
            a1 += 2 * pi
        else:
            a0 += 2 * pi
    assert abs(a1 - a0) < 3/4 * pi + 1e-5, f"Angle at joint {i} is too sharp."
    d = pi - (a1 - a0)
    L = r / sin(d/2)
    if a0 > a1:
        L *= -1
    h = pi/2 + (a0 + a1)/2
    cx = p[i].x + L * cos(h)
    cy = p[i].y + L * sin(h)
    t0 = -pi/2 + a0
    t1 = -pi/2 + a1
    if a0 > a1:
        t0 += pi
        t1 += pi
    # Calculate finish time
    arc_length = r * abs(a1 - a0)
    nominal_speed = hypot(p[i-1].x - p[i].x, p[i-1].y - p[i].y) / (p[i].t - p[i-1].t)
    t_finish = p[i].t + 1/2 * arc_length / nominal_speed
    return ArcSegment(r, cx, cy, t0, t1, t_finish)

def connecting_segment(p, i, j, r):
    # Calculate line direction
    dy = p[j].y - p[i].y
    dx = p[j].x - p[i].x
    L = hypot(dx, dy)
    if L == 0:
        return None
    ex = dx / L
    ey = dy / L
    # Calculate rotations at endpoints
    if i == 0:
        start_offset = 0
    else:
        start_rotation = departion_heading(p, i) - arrival_heading(p, i)
        if start_rotation == 0:
            start_offset = 0
        else:
            start_offset = r * abs(tan(start_rotation/2))
    if j == len(p) - 1:
        end_offset = 0
    else:
        end_rotation = departion_heading(p, j) - arrival_heading(p, j)
        if end_rotation == 0:
            end_offset = 0
        else:
            end_offset = r * abs(tan(end_rotation/2))
    # Calculate line endpoints
    assert L >= start_offset + end_offset + 1e-5, "Arcs overlap as turning radius is too high."
    x0 = p[i].x + start_offset * ex
    x1 = p[j].x - end_offset * ex
    y0 = p[i].y + start_offset * ey
    y1 = p[j].y - end_offset * ey
    # Calculate time at the end of the path
    if end_offset == 0:
        t_finish = p[j].t
    else:
        nominal_speed = L / (p[j].t - p[i].t)
        end_arc_length = r * abs(end_rotation)
        t_finish = p[j].t - 1/2 * end_arc_length / nominal_speed
    # Return
    return LineSegment(x0, y0, x1, y1, t_finish)

def arrival_heading(p, i):
    assert i >= 1
    assert i < len(p)
    return atan2(p[i].y - p[i-1].y, p[i].x - p[i-1].x)

def departion_heading(p, i):
    assert i >= 0
    assert i+1 < len(p)
    return atan2(p[i+1].y - p[i].y, p[i+1].x - p[i].x)

def _visualize_segments(segments, details=True):
    import matplotlib.pyplot as plt
    import numpy as np
    for s in segments:
        if type(s) is LineSegment:
            plt.plot([s.x0, s.x1], [s.y0, s.y1], 'k-')
            if details:
                plt.plot(s.x1, s.y1, 'k.')
                plt.annotate('  t = %.2f' % s.finish_t, (s.x1, s.y1))
        elif type(s) is ArcSegment:
            t = np.linspace(s.a0, s.a1, 20)
            plt.plot(s.cx + s.r * np.cos(t), s.cy + s.r * np.sin(t), 'k-')
            if details:
                plt.plot(s.cx + s.r * cos(s.a1), s.cy + s.r * sin(s.a1), 'k.')
                plt.annotate('  t = %.2f' % s.finish_t, (s.cx + s.r * cos(s.a1), s.cy + s.r * sin(s.a1)))
    plt.axis('equal')

def test_visualize():
    import matplotlib.pyplot as plt
    path = [
        Waypoint(0, 0, 0),
        Waypoint(1, 0, 1),
        Waypoint(1, 1, 2),
        Waypoint(1, 2, 3),
        Waypoint(1, 3, 4),
        Waypoint(2, 4, 5),
        Waypoint(2, 3, 6),
        Waypoint(3, 4, 7),
        Waypoint(3, 5, 8),
        Waypoint(2, 5, 9),
        Waypoint(2, 6, 10),
        Waypoint(4, 6, 11),
        Waypoint(4, 5, 12),
        Waypoint(5, 5, 13),
        Waypoint(5, 4, 14),
        Waypoint(4, 4, 15),
    ]
    segments = segment_path(path, 0.1)
    for p in path:
        plt.plot(p.x, p.y, 'rx')
    _visualize_segments(segments)
    plt.show()

if __name__ == "__main__":
    test_visualize()