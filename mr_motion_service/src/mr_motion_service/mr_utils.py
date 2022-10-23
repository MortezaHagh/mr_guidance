# pyright: reportMissingImports=false

from mrpp_dsl.distance import distance


class TopNode(object):
    def __init__(self, robot, dist_type2):
        self.node = robot.goal_node
        self.h_cost = distance(
            robot.xs, robot.ys, robot.xt, robot.yt, dist_type2)
        self.key = [self.h_cost, 0]
        self.ind = 0


class Open(object):
    def __init__(self, top_node):
        self.list = [top_node]
        self.count = 1
