import numpy as np
import matplotlib.pyplot as plt
from mrpp_dsl.model_inputs import ModelInputs


def complete_robot(self, nodes_count, id):
    self.goal_i = 1
    self.km = 0
    self.id = id+1
    self.csp_flag = True
    self.s_goal = self.goal_node
    self.s_last = self.start_node
    self.path = [self.start_node]       # traversed path
    self.pred_path = [self.start_node]  # planned path
    self.pred_path_t = [self.start_node]  # planned path
    self.G = np.inf*np.ones(nodes_count)
    self.RHS = np.inf*np.ones(nodes_count)
    self.RHS[self.goal_node] = 0
    self.start = {'node': self.start_node, 'key': np.inf*np.ones(2)}
    self.times = [0]
    self.actions = ['wait']
    self.dirs = [self.heading]
    self.res_path = [self.start_node]  # reserved path for traverse


class RobotInp(object):
    def __init__(self, inputs):
        self.xs = inputs.xs
        self.ys = inputs.ys 
        self.xt = inputs.xt 
        self.yt = inputs.yt 
        self.ids = inputs.ids
        self.robot_count = len(inputs.ids)


class Map(object):
    def __init__(self, inputs):
        self.lim = inputs.lim
        self.x_min = inputs.x_min
        self.y_min = inputs.y_min
        self.x_max = inputs.x_max
        self.y_max = inputs.y_max
        self.nx = self.x_max - self.x_min + 1
        self.ny = self.y_max - self.y_min + 1


class Robot(object):
    def __init__(self, map, xs, ys, xt, yt, heading, ts, id, nodes_count):

        self.xs = xs
        self.ys = ys
        self.xt = xt
        self.yt = yt
        self.ts = ts
        self.heading = np.deg2rad(heading)
        self.start_node = (self.ys - map.y_min)*(map.nx) + self.xs-map.x_min
        self.goal_node = (self.yt - map.y_min)*(map.nx) + self.xt-map.x_min
        complete_robot(self, nodes_count, id)


class RobotN(object):
    def __init__(self, nodes, start_node, goal_node, heading, ts, id, nodes_count):

        self.xs = nodes.x[start_node]
        self.ys = nodes.y[start_node]
        self.xt = nodes.x[goal_node]
        self.yt = nodes.y[goal_node]
        self.heading = np.deg2rad(heading)
        self.ts = ts
        self.start_node = start_node
        self.goal_node = goal_node
        complete_robot(self, nodes_count, id)


class Obstacles(object):
    def __init__(self, map, inputs):
        self.r = 0.25
        self.x = inputs.x_obst
        self.y = inputs.y_obst
        self.count = len(self.x)
        self.nodes = [(y-map.y_min)*map.nx + x - map.x_min for x, y in zip(self.x, self.y)]


class ObstaclesN(object):
    def __init__(self, nodes, inputs):
        self.r = 0.25
        self.x = [nodes.x[n] for n in inputs.obst_nodes]
        self.y = [nodes.y[n] for n in inputs.obst_nodes]
        self.count = len(inputs.obst_nodes)
        self.nodes = inputs.obst_nodes


class Nodes(object):
    def __init__(self, map):
        self.count = map.nx*map.ny
        self.x = [x for x in range(map.x_min, map.x_max+1)]*map.ny
        self.y = [y for y in range(map.y_min, map.y_max+1) for x in range(map.nx)]


class CreateModel(object):
    def __init__(self, settings):
        print('Create Base Model')

        # model inputs
        inputs = ModelInputs(settings)

        # Map
        map = Map(inputs)
        self.map = map

        # Nodes
        self.nodes = Nodes(map)

        #
        self.goals = inputs.goals
        for i in range(len(inputs.goals)):
            n = self.goals[i].node
            self.goals[i].x = self.nodes.x[n]
            self.goals[i].y = self.nodes.y[n]

        # Obstacles
        if inputs.method == "node":
            self.obsts = ObstaclesN(self.nodes, inputs)
        else:  # coords
            self.obsts = Obstacles(map, inputs)

        # 
        self.robots_i = RobotInp(inputs) 
        
        # Robot
        self.robot_count = inputs.robot_count
        heading = inputs.heading
        self.robots = []

        if inputs.method == "node":
            s_nodes = inputs.s_nodes
            g_nodes = inputs.g_nodes
            ts = inputs.ts
            for i in range(self.robot_count):
                self.robots.append(RobotN(self.nodes, s_nodes[i], g_nodes[i], heading[i], ts[i], i, self.nodes.count))
        else:  # coords
            xs = inputs.xs
            ys = inputs.ys
            xt = inputs.xt
            yt = inputs.yt
            ts = inputs.ts

            for i in range(self.robot_count):
                self.robots.append(Robot(map, xs[i], ys[i], xt[i], yt[i], heading[i], ts[i], i, self.nodes.count))


if __name__ == '__main__':
    from mrpp_dsl.plotter import Plotter
    model = CreateModel(map_id=10)
    plotter = Plotter(model)
    plt.show()
