import numpy as np
import matplotlib.pyplot as plt
from plot_model import plot_model


class Map(object):
    def __init__(self):
        lim = 28
        self.lim = lim
        self.x_min = 1
        self.y_min = 1
        self.x_max = lim
        self.y_max = lim
        self.nx = self.x_max - self.x_min + 1
        self.ny = self.y_max - self.y_min + 1


class Robot(object):
    def __init__(self, map, xs, ys, xt, yt, heading, id, nodes_count):

        self.xs = xs
        self.ys = ys
        self.xt = xt
        self.yt = yt
        self.heading = np.deg2rad(np.random.choice([0, 90, 180, 270], 1)[-1])
        self.start_node = (self.ys - map.y_min)*(map.nx) + \
            self.xs-map.x_min
        self.goal_node = (self.yt - map.y_min)*(map.nx) + \
            self.xt-map.x_min

        self.km = 0
        self.id = id+1
        self.csp_flag = True
        self.s_goal = self.goal_node
        self.s_last = self.start_node
        self.path = [self.start_node]
        self.prev_path = [self.start_node]
        self.G = np.inf*np.ones(nodes_count)
        self.RHS = np.inf*np.ones(nodes_count)
        self.RHS[self.goal_node] = 0
        self.start = {'node': self.start_node, 'key': np.inf*np.ones(2)}
        self.actions = ['wait']
        self.dirs = [self.heading]
        self.times = [0]
        self.res_path = [self.start_node]


class Obstacles(object):
    def __init__(self, map):
        self.r = 0.25
        xc1 = [3, 3, 3, 5, 5, 5, 7, 7, 7, 9, 9, 9, 11, 11, 11]
        yc1 = [3, 4, 5, 3, 4, 5, 3, 4, 5, 3, 4, 5, 3, 4, 5]

        xc1 = [x+1 for x in xc1]
        yc1 = [y+1 for y in yc1]

        xc2 = xc1*4
        yc2 = yc1 + [y+6 for y in yc1] + \
            [y+12 for y in yc1] + [y+18 for y in yc1]

        xc3 = [x+12 for x in xc2]
        yc3 = yc2

        self.x = xc2 + xc3
        self.y = yc2 + yc3

        self.count = len(self.x)
        self.nodes = [(y-map.y_min)*map.nx + x-map.x_min
                      for x, y in zip(self.x, self.y)]


class Nodes(object):
    def __init__(self, map):
        self.count = map.nx*map.ny
        self.x = [x for x in range(map.x_min, map.x_max+1)]*map.ny
        self.y = [y for y in range(map.y_min, map.y_max+1)
                  for x in range(map.nx)]


class CreateModel(object):
    def __init__(self):
        print('Create Base Model')

        # Map
        map = Map()
        self.map = map

        # Obstacles
        self.obst = Obstacles(map)

        # Nodes
        self.nodes = Nodes(map)

        # Robot
        self.robot_count = 29
        self.robots = []
        dir = [0 for i in range(self.robot_count)]
        xs = [1, 25,  5, 20,  5, 12,  1,  2,  4,  1,  8, 17,  1, 15,
              2, 24,  6, 21, 25, 10,  4, 10, 17, 21, 13, 17, 19, 22,  1]
        ys = [4,  4,  7,  1,  1,  1, 14, 19, 19, 16,  1,  1, 11,  4,
              1,  1,  9,  4, 18,  1,  1,  9,  4,  9,  1,  9,  9,  1, 21]
        xt = [21,  4,  1,  5, 21, 12, 12, 24, 21, 25,  8, 17, 24,  6,
              25,  1, 17,  6, 10, 10,  4, 24, 15, 17, 13, 15, 11,  6, 23]
        yt = [14, 14, 12, 23, 23, 25, 19, 19, 19, 16, 25, 24, 14, 19,
              23, 24, 14, 14, 14, 19, 25,  9, 23, 19, 23, 19, 23, 25, 11]

        for i in range(self.robot_count):
            self.robots.append(
                Robot(map, xs[i], ys[i], xt[i], yt[i], dir[i], i, self.nodes.count))


if __name__ == '__main__':
    from plot_model import plot_model
    model = CreateModel()
    plot_model(model)
    plt.show()
