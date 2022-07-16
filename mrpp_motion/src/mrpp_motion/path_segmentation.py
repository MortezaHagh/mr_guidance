#!/bin/env python3

from collections import namedtuple
from math import atan2, sin, cos, tan, pi, hypot
from typing import List, Union

Waypoint = namedtuple('Waypoint', ['x', 'y', 't'])
LineSegment = namedtuple('LineSegment', ['x0', 'y0', 'x1', 'y1', 't0', 't1'])
ArcSegment = namedtuple('ArcSegment', ['r', 'cx', 'cy', 'a0', 'a1', 't0', 't1'])
WaitSegment = namedtuple('WaitSegment', ['t0', 't1'])
PureRotationSegment = namedtuple('PureRotationSegment', ['a0', 'a1', 't0', 't1'])
PathSegment = Union[LineSegment, ArcSegment, WaitSegment, PureRotationSegment]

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
    if ((p[i].x == p[i-1].x) and (p[i].y == p[i-1].y)) or \
        ((p[i].x == p[i+1].x) and (p[i].y == p[i+1].y)):
        return None  # It's stop, rotate, go. Stop and go are implicit, hence None. rotate is handled by connecting_segment
    # calculate arc:
    a0, a1 = closest_rotation_pair(arrival_heading(p, i), departion_heading(p, i))
    if abs(a1 - a0) > 3/4 * pi + 1e-5:
        # Too sharp. Use pure rotation. No arc.
        t_rot = 1  # TODO: use max_rot_rate
        return PureRotationSegment(a0, a1, p[i].t - t_rot/2, p[i].t + t_rot/2)
    d = pi - (a1 - a0)
    L = r / sin(d/2)
    if a0 > a1:
        L *= -1
    h = pi/2 + (a0 + a1)/2
    cx = p[i].x + L * cos(h)
    cy = p[i].y + L * sin(h)
    a0_ = -pi/2 + a0
    a1_ = -pi/2 + a1
    if a0 > a1:
        a0_ += pi
        a1_ += pi
    # Calculate finish time
    arc_length = r * abs(a1 - a0)
    nominal_speed = hypot(p[i-1].x - p[i].x, p[i-1].y - p[i].y) / (p[i].t - p[i-1].t)
    t_arc = arc_length / nominal_speed
    t0 = p[i].t - 1/2 * t_arc
    t1 = p[i].t + 1/2 * t_arc
    return ArcSegment(r, cx, cy, a0_, a1_, t0, t1)

def connecting_segment(p, i, j, r):
    # Calculate line direction
    dy = p[j].y - p[i].y
    dx = p[j].x - p[i].x
    L = hypot(dx, dy)
    # Handle the cases with no displacement
    if L == 0:
        if i == 0 or j == len(p) - 1 or arrival_heading(p, i) == departion_heading(p, j):
            return WaitSegment(t0=p[i].t, t1=p[j].t)
        else:
            return PureRotationSegment(arrival_heading(p, i), departion_heading(p, j), p[i].t, p[j].t)
    # Calculate rotations at endpoints
    ## Start offset:
    if i == 0:
        start_offset = 0
        start_time_offset = 0
    elif p[i-1].x == p[i].x and p[i-1].y == p[i].y:
        start_offset = 0  # no arc at start, only pure rotation which does not affect this step.
        start_time_offset = 0
    else:
        start_rotation_a0, start_rotation_a1 = closest_rotation_pair(departion_heading(p, i), arrival_heading(p, i))
        start_rotation = start_rotation_a1 - start_rotation_a0
        if start_rotation == 0 or abs(start_rotation) > 3 * pi / 4:  # No turn or sharp turn
            start_offset = 0
            t_rot = 1  # TODO: use max_omega
            start_time_offset = t_rot/2
        else:  # Arc turn
            start_offset = r * abs(tan(start_rotation/2))
            nominal_speed = L / (p[j].t - p[i].t)
            start_arc_length = r * abs(start_rotation)
            start_time_offset = - 1/2 * start_arc_length / nominal_speed
    # End offset
    if j == len(p) - 1:
        end_offset = 0
        end_time_offset = 0
    elif p[j+1].x == p[j].x and p[j+1].y == p[j].y:
        # no arc at end, only pure rotation which does not affect this step.
        end_offset = 0
        end_time_offset = 0
    else:
        end_rotation_a0, end_rotation_a1 = closest_rotation_pair(departion_heading(p, j), arrival_heading(p, j))
        end_rotation = end_rotation_a1 - end_rotation_a0
        if end_rotation == 0:
            end_offset = 0
            end_time_offset = 0
        elif abs(end_rotation) > 3 * pi / 4 + 1e-5:
            end_offset = 0
            t_rot = 1  # TODO: use max_omega
            end_time_offset = -t_rot/2
        else:
            end_offset = r * abs(tan(end_rotation/2))
            nominal_speed = L / (p[j].t - p[i].t)  # TODO: use arc_speed
            end_arc_length = r * abs(end_rotation)
            end_time_offset = - 1/2 * end_arc_length / nominal_speed
    # Calculate line endpoints
    assert L >= start_offset + end_offset + 1e-5, "Arcs overlap as turning radius is too high."
    ex = dx / L
    ey = dy / L
    x0 = p[i].x + start_offset * ex
    x1 = p[j].x - end_offset * ex
    y0 = p[i].y + start_offset * ey
    y1 = p[j].y - end_offset * ey
    # Return
    return LineSegment(x0, y0, x1, y1, p[i].t + start_time_offset, p[j].t + end_time_offset)

def arrival_heading(p, i):
    assert i >= 1
    assert i < len(p)
    return atan2(p[i].y - p[i-1].y, p[i].x - p[i-1].x)

def departion_heading(p, i):
    assert i >= 0
    assert i+1 < len(p)
    return atan2(p[i+1].y - p[i].y, p[i+1].x - p[i].x)

# This is to replace a 359 deg CW rotation with a 1 CCW 1 deg rotation.
# gets: a0, a1: initial and final angles
# returns: a0, a1: initial and final angles but the numeric range between a0 and a1 are the intermediate angles
def closest_rotation_pair(a0, a1):
    if abs(a1 - a0) > pi:
        if a1 < a0:
            a1 += 2 * pi
        else:
            a0 += 2 * pi
    return a0, a1

def _visualize_segments(segments, details=True):
    import matplotlib.pyplot as plt
    import numpy as np
    for s in segments:
        if type(s) is LineSegment:
            plt.plot([s.x0, s.x1], [s.y0, s.y1], 'k-')
            if details:
                plt.plot(s.x1, s.y1, 'k.')
                plt.annotate('  t = %.2f' % s.t1, (s.x1, s.y1))
        elif type(s) is ArcSegment:
            t = np.linspace(s.a0, s.a1, 20)
            plt.plot(s.cx + s.r * np.cos(t), s.cy + s.r * np.sin(t), 'k-')
            if details:
                plt.plot(s.cx + s.r * cos(s.a1), s.cy + s.r * sin(s.a1), 'k.')
                plt.annotate('  t = %.2f' % s.t1, (s.cx + s.r * cos(s.a1), s.cy + s.r * sin(s.a1)))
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

def test_segment():
    path = [
        Waypoint(0, 0, 0),
        Waypoint(1, 0, 1),
        Waypoint(1, 1, 2),
        Waypoint(1, 1, 3),
        Waypoint(2, 1, 4),
        Waypoint(1, 1, 5),
        Waypoint(1, 1, 6),
        Waypoint(0, 1, 7),
    ]
    segments = segment_path(path, 0.1)
    assert type(segments[0]) is LineSegment
    assert segments[0].x0 == 0
    assert segments[0].y0 == 0
    assert segments[0].x1 == 0.9
    assert segments[0].y1 == 0
    assert abs(segments[0].t1 - 1) < 0.1
    assert type(segments[1]) is ArcSegment
    assert abs(segments[1].cx - 0.9) < 1e-5
    assert abs(segments[1].cy - 0.1) < 1e-5
    assert abs(segments[1].a0 % (2 * pi) - 3/2*pi) < 1e-5
    assert abs(segments[1].a1 % (2 * pi)) < 1e-5
    assert abs(segments[1].t1 - 1) < 0.1
    assert type(segments[2]) is LineSegment
    assert segments[2].x0 == 1
    assert abs(segments[2].y0 - 0.1) < 1e-5
    assert segments[2].x1 == 1
    assert abs(segments[2].y1 - 1) < 1e-5
    assert type(segments[3]) is PureRotationSegment
    assert abs(segments[3].a0 % (2*pi) - pi/2) < 1e-5
    assert abs(segments[3].a1 % (2*pi)) < 1e-5
    assert type(segments[4]) is LineSegment
    assert segments[4].x0 == 1
    assert segments[4].y0 == 1
    assert segments[4].x1 == 2
    assert segments[4].y1 == 1
    assert type(segments[5]) is PureRotationSegment
    assert abs(segments[5].a0 % (2*pi)) < 1e-5
    assert abs(segments[5].a1 % (2*pi) - pi) < 1e-5
    assert type(segments[6]) is LineSegment
    assert segments[6].x0 == 2
    assert segments[6].y0 == 1
    assert segments[6].x1 == 1
    assert segments[6].y1 == 1
    assert type(segments[7]) is WaitSegment
    assert segments[7].t1 == 6
    assert type(segments[8]) is LineSegment
    assert segments[8].x0 == 1
    assert segments[8].y0 == 1
    assert segments[8].x1 == 0
    assert segments[8].y1 == 1
    for i in range(1, len(segments)):
        assert abs(segments[i].t0 - segments[i-1].t1) < 0.3  # TODO: use arc_speed for better accuracy

if __name__ == "__main__":
    test_segment()
    test_visualize()
