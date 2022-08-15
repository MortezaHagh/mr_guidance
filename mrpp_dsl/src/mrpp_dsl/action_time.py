import numpy as np


def action_time(robot, ac_time, dtheta=0, k=0):
    t0 = robot.times[-1]
    if robot.actions[-1] == "wait":
        t = robot.times[-1]

    if k == 0:
        if robot.actions[-2] in ["turn", "wait"]:  # ***
            t = t0 + 2.75
        else:
            t = t0 + 2.5

    if k == 1:
        t = t0 + 1.74
        if dtheta > np.pi/2:
            t = t + 1.57
        robot.times.append(round(t, 2))

        t = t + 2.75

    robot.times.append(round(t, 2))
    ac_time = max(ac_time, t)
    return robot, ac_time


def action_time_fix(edge_time, robot, ac_time, dtheta=0, k=0):
    t0 = robot.times[-1]
    t = t0

    if k == 1:
        t = t0 + edge_time
        if dtheta > np.pi/2:
            t = t + edge_time
        robot.times.append(round(t, 2))

    t = t + edge_time
    robot.times.append(round(t, 2))

    ac_time = max(ac_time, t)
    return robot, ac_time
