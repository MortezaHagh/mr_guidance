import numpy as np
from mrpp_dsl.distance import distance


# calculate robots priority based on distance
def cal_priority(model, robots, robot_list):
    priority_list = []

    dists = np.array([])
    for i in robot_list:
        robot = robots[i]
        current_node = robot.path[-1]
        x = model.nodes.x[current_node]
        y = model.nodes.y[current_node]
        d = distance(x, y, robot.xt, robot.yt, model.dist_type)
        dists = np.append(dists, d)

    inds = np.argsort(dists)
    robot_list = np.array(robot_list)
    priority_list = robot_list[inds]

    return priority_list


# calculate robots priority based on action times and distance
def cal_priority_time(model, robots, robot_list):
    priority_list = []

    dists = np.array([])
    for i in robot_list:
        robot = robots[i]
        current_node = robot.path[-1]
        x = model.nodes.x[current_node]
        y = model.nodes.y[current_node]
        d = distance(x, y, robot.xt, robot.yt, model.dist_type)
        dists = np.append(dists, d)

    times = [robots[i].times[-1] for i in robot_list]
    times = np.array(times)

    m = [dists, times]
    inds = np.lexsort(m)

    robot_list = np.array(robot_list)
    priority_list = robot_list[inds]

    return priority_list
