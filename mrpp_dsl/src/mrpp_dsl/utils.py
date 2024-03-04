import numpy as np
from copy import copy
from cmath import sqrt


class TopNode(object):
    def __init__(self):
        self.node = None
        self.h_cost = None
        self.key = None
        self.ind = None


class Open(object):
    def __init__(self, top_node):
        self.list = [top_node]
        self.count = 1
        self.nodes = [top_node.node]
        # self.heap = [((top_node.key[0], top_node.key[1], np.random.rand()), top_node)]


def distance(x1, y1, x2, y2, type):
    if type == 'euclidean':
        dist = sqrt((x1-x2)**2+(y1-y2)**2)
    elif type == 'manhattan':
        dist = abs(x1-x2) + abs(y1-y2)
    return dist


def turn_cost(start_node, succ, model, current_dir):
    dtheta = []
    y = model.nodes.y[start_node]
    x = model.nodes.x[start_node]

    for i in succ:
        dy = model.nodes.y[i]-y
        dx = model.nodes.x[i]-x
        theta = np.arctan2(dy, dx)
        dt = np.arctan2(np.sin(theta-current_dir), np.cos(theta-current_dir))
        dtheta.append(dt)

    return dtheta


def initialize(model):
    open = []
    robots = []
    update_list = []
    for robot in model.robots:

        #
        model.GV[robot.start_node] = robot.id
        robots.append(copy(robot))
        update_list.append([])

        # open
        top_node = TopNode()
        top_node.node = robot.goal_node
        top_node.h_cost = distance(robot.xs, robot.ys, robot.xt, robot.yt, model.dist_type2)
        top_node.key = [top_node.h_cost+0, 0]
        top_node.ind = 0
        open.append(Open(top_node))

    # environment changes
    update_list.append([])

    return open, robots, update_list
