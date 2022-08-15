from copy import copy
from mrpp_dsl.distance import distance


class TopNode(object):
    def __init__(self, model, id):
        self.node = model.robots[id].goal_node
        self.h_cost = distance(model.robots[id].xs, model.robots[id].ys,
                               model.robots[id].xt, model.robots[id].yt, model.dist_type2)
        self.key = [self.h_cost, 0]
        self.ind = 0


class Open(object):
    def __init__(self, top_node):
        self.list = [top_node]
        self.count = 1


def initialize(model):
    open = []
    robots = []
    update_list = []
    for ir, robot in enumerate(model.robots):
        model.GV[robot.start_node] = robot.id
        robots.append(copy(robot))
        top_node = TopNode(model, ir)
        open.append(Open(top_node))
        update_list.append([])

    # environment changes
    update_list.append([])

    return open, robots, update_list
