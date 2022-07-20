import numpy as np
from mrpp_dsl.distance import distance


def cal_priority(model, robots, robot_list):
    priority_list = []

    dists = np.array([])
    for i in robot_list:
        robot = robots[i]
        n = robot.path[-1]
        x = model.nodes.x[n]
        y = model.nodes.y[n]
        d = distance(x, y, robot.xt, robot.yt, model.dist_type)
        dists = np.append(dists, d)

    inds = np.argsort(dists)
    robot_list = np.array(robot_list)
    priority_list = robot_list[inds]

    return priority_list


def cal_priority_time(model, robots, robot_list):
    priority_list = []

    dists = np.array([])
    for i in robot_list:
        robot = robots[i]
        n = robot.path[-1]
        x = model.nodes.x[n]
        y = model.nodes.y[n]
        d = distance(x, y, robot.xt, robot.yt, model.dist_type)
        dists = np.append(dists, d)
    
    times = [r.times[-1] for r in robots]
    times = np.array(times)
    
    m = [dists, times]
    inds = np.lexsort(m)

    robot_list = np.array(robot_list)
    priority_list = robot_list[inds]

    return priority_list