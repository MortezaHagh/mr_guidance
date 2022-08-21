import numpy as np
from mrpp_dsl.reorder import reorder
from mrpp_dsl.cal_cost import cal_cost
from mrpp_dsl.node_to_dir import node_to_dir
# from mrpp_dsl.node_to_lengs import node_to_lengs
from mrpp_dsl.cal_smoothness import cal_smoothness


class Path(object):
    def __init__(self, model, robot):
        # # path summery
        # nodes = np.array(robot.path)
        # inds = np.where(np.diff(nodes) != 0)
        # inds = np.append(inds, len(nodes)-1)
        # self.nodes = nodes[inds]

        # headings: for robots control
        # dirs: for calculating smoothness

        robot.dirs.pop(0)
        robot.dirs.append(robot.dirs[-1])
        headings = np.rad2deg(robot.dirs)
        actions = np.array(robot.actions)
        self.nodes = np.array(robot.path)
        # self.headings, self.actions = headings, actions
        [self.headings, self.actions] = reorder(headings, actions)
        self.headings_rad = np.deg2rad(self.headings)
        self.x = np.array([model.nodes.x[i] for i in self.nodes])
        self.y = np.array([model.nodes.y[i] for i in self.nodes])
        # degree for smoothness calculations
        self.dirs = node_to_dir(self.x, self.y)
        # self.lengs = node_to_lengs(self.x, self.y, model.dist_type)
        self.smoothness = round(cal_smoothness(self.nodes, self.dirs), 1)
        self.length = cal_cost(self.x, self.y)
        self.turns = round(self.smoothness/90, 1)
        self.makespan = len(self.actions)-1
        self.times = np.array(robot.times)
