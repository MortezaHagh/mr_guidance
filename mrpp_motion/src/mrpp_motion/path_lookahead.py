from math import acos, sin, cos, hypot, pi, atan2
from typing import List, Tuple, Union

import numpy as np

from mrpp_motion.path_segmentation import PathSegment, LineSegment, ArcSegment
import mrpp_motion.path_segmentation as ps


def lookahead(path: List[PathSegment], robot_x, robot_y, robot_heading, lookahead_radius) -> Union[Tuple[float, float], None]:
    intersections_ = []
    for segment in path:
        intersections_.extend(intersections(segment, robot_x, robot_y, lookahead_radius))
    assert len(intersections_) <= 2, "Too many intersections. Lookahead radius is probably too high."
    if len(intersections_) == 0:
        return None
    return closest_to_heading(intersections_, robot_x, robot_y, robot_heading)

def intersections(segment: PathSegment, robot_x, robot_y, lookahead_radius):
    if type(segment) is LineSegment:
        return intersect_line_circle(
            segment.x0,
            segment.y0,
            segment.x1,
            segment.y1,
            robot_x,
            robot_y,
            lookahead_radius
        )
    if type(segment) is ArcSegment:
        return intersect_arc_circle(
            segment.cx,
            segment.cy,
            segment.r,
            segment.a0,
            segment.a1,
            robot_x,
            robot_y,
            lookahead_radius
        )

def intersect_line_circle(x0, y0, x1, y1, cx, cy, r):
    if abs(x0 - x1) < 1e-5:
        # Swap coordinates for vertical lines
        P = intersect_line_circle(y0, x0, y1, x1, cy, cx, r)
        return list(map(lambda p: (p[1], p[0]), P))
    # Calculations are relative to origin of the circle
    # y = mx + b
    # x^2 + y^2 = r^2
    # --> (1 + m^2) x^2 + 2mb x + b^2 - r^2 = 0
    m = (y1 - y0) / (x1 - x0)  # invariant under translation
    b = (y1 - cy) - m * (x1 - cx)  # note the transformation to circle-centered coordinates
    X = np.roots([1 + m ** 2, 2 * m * b, b ** 2 - r ** 2])
    P = [(x + cx, m*x + b + cy) for x in X]  # transform back to global coordinates
    def validate_point(p):
        x, y = p
        if np.iscomplex(x) or np.iscomplex(y):
            return False
        x_in_limit = (x >= x0 and x <= x1) or (x <= x0 and x >= x1)
        y_in_limit = (y >= y0 and y <= y1) or (y <= y0 and y >= y1)
        return x_in_limit and y_in_limit
    return list(set(filter(validate_point, P)))

def intersect_arc_circle(acx, acy, ar, a0, a1, cx, cy, r):
    d = hypot(acy - cy, acx - cx)
    # ar^2 = r^2 + d^2 - 2*r*d*cos(t)
    # where t is the angle between arc center and intersection, viewed from the robot
    cos_t = (-ar**2 + r**2 + d**2) / (2*r*d)
    if abs(cos_t) > 1:
        return []
    t = acos(cos_t)
    t_abs_1 = t + atan2(acy - cy, acx - cx)
    t_abs_2 = -t + atan2(acy - cy, acx - cx)
    p1 = cx + r * cos(t_abs_1), cy + r * sin(t_abs_1)
    p2 = cx + r * cos(t_abs_2), cy + r * sin(t_abs_2)
    def validate_point(p):
        nonlocal a0, a1
        x, y = p
        a = atan2(y - acy, x - acx)
        if a1 < a0:
            a0, a1 = a1, a0
        while a < a0:
            a += 2 * pi
        # Now a > a0:
        if a <= a1:
            return True
        else:
            return False
    return list(set(filter(validate_point, [p1, p2])))

# Returns the point that has the smallest angular divergence from the heading
def closest_to_heading(P: List[Tuple[float, float]], robot_x, robot_y, robot_heading):
    def angular_divergence(p):
        x, y = p
        heading_to_point = atan2(y - robot_y, x - robot_x)
        d = robot_heading - heading_to_point
        # bring it to the [-pi, pi] range
        if d > pi:
            d -= 2 * pi
        if d < -pi:
            d += 2 * pi
        return abs(d)
    v = list(map(angular_divergence, P))
    i = np.argmin(v)
    return P[i]


def point_exists(P, x, y):
        for x_, y_ in P:
            if abs(x_ - x) < 1e-2 and abs(y_ - y) < 1e-2:
                return True
        return False

def test_intersect_line_circle():
    # horizontal line
    P = intersect_line_circle(0, 0, 2, 0, 0, 0, 1)
    assert len(P) == 1
    assert point_exists(P, 1, 0)
    # diagonal line
    P = intersect_line_circle(0, 0, 2, 2, 0, 0, 1)
    assert len(P) == 1
    assert point_exists(P, 0.707, 0.707)
    # vertical line
    P = intersect_line_circle(0, 0, 0, 2, 0, 0, 1)
    assert len(P) == 1
    assert point_exists(P, 0, 1)
    # long vertical line
    P = intersect_line_circle(0, -2, 0, 2, 0, 0, 1)
    assert len(P) == 2
    assert point_exists(P, 0, 1)
    assert point_exists(P, 0, -1)
    # tangent line
    P = intersect_line_circle(0, 0, 0, 2, 1, 1, 1)
    assert len(P) == 1
    assert point_exists(P, 0, 1)
    # cutting line
    P = intersect_line_circle(-1, 0.5, 1, 0.5, 0, 0, 1)
    assert len(P) == 2
    assert point_exists(P, 0.866, 0.5)
    assert point_exists(P, -0.866, 0.5)
    # non-intersecting line
    P = intersect_line_circle(-1, 4, 1, 4, 0, 0, 1)
    assert len(P) == 0
    P = intersect_line_circle(0, 3, 0, 2, 0, 0, 1)
    assert len(P) == 0

def test_intersect_arc_circle():
    # non-intersecting
    P = intersect_arc_circle(3, 0, 1, 0, 2*pi, 0, 0, 1)
    assert len(P) == 0
    # touching
    P = intersect_arc_circle(2, 0, 1, 0, 2*pi, 0, 0, 1)
    assert point_exists(P, 1, 0)
    # intersecting
    P = intersect_arc_circle(1, 0, 1, 0, 2*pi, 0, 0, 1)
    assert point_exists(P, 0.5, 0.866)
    assert point_exists(P, 0.5, -0.866)

def test_closest_to_heading():
    p = closest_to_heading([(1, 1), (1, 0)], 0, 0, 3.14)
    assert point_exists([p], 1, 1)

def test_repeated_lookahead():
    import matplotlib.pyplot as plt
    path = [
        ps.Waypoint(0, 0, 0),
        ps.Waypoint(1, 0, 1),
        ps.Waypoint(1, 1, 2),
        ps.Waypoint(1, 2, 3),
        ps.Waypoint(1, 3, 4),
        ps.Waypoint(2, 4, 5),
        ps.Waypoint(2, 3, 6),
        ps.Waypoint(3, 4, 7)
    ]
    segments = ps.segment_path(path, 0.1)
    ps._visualize_segments(segments, details=False)
    x = 0
    y = 0
    h = 0
    while hypot(x - 3, y - 4) > 0.2:
        p = lookahead(segments, x, y, h, 0.07)
        assert p
        h = atan2(p[1] - y, p[0] - x)
        if p[0] < x:
            break
        x, y = p
        plt.plot(x, y, 'r.')
    plt.show()


if __name__ == "__main__":
    test_intersect_line_circle()
    test_intersect_arc_circle()
    test_closest_to_heading()
    test_repeated_lookahead()    
    print("All tests passed")
