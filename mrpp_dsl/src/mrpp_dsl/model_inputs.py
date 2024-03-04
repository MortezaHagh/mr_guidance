import os
import json
import numpy as np


class Goals:
    def __init__(self, node):
        self.x = None
        self.y = None
        self.node = node


class ModelInputs():
    def __init__(self, settings):
        print("Inputs for creating model")

        #
        map_id = settings.map_id
        self.nr = settings.nr
        self.settings = settings
        self.ind = 1

        #
        self.method = "coords"  # coords
        self.lim = None
        self.x_min = None
        self.y_min = None
        self.x_max = None
        self.y_max = None
        self.obst_count = None
        self.x_obst = None
        self.y_obst = None
        self.obst_nodes = []
        self.robot_count = None
        self.heading = None
        self.xs = None
        self.ys = None
        self.ts = None
        self.xt = None
        self.yt = None
        self.s_nodes = None
        self.g_nodes = None
        self.goals = []

        #
        if map_id == 1:
            self.map1_2()
        elif map_id == 2:
            self.map2()
        elif map_id == 3:
            self.map3()
        elif map_id == 4:
            self.map4()
        elif map_id == 5:
            self.map5()
        elif map_id == 6:
            self.map_ware1()
        elif map_id == 7:
            self.map7()
        elif map_id == 8:
            self.map_to_json()
        elif map_id == 100:
            self.from_json()
        elif map_id == 200:
            self.map_f_11()

        # map_f_11
        # map_f_test_visualize
        # map_f_warehouse_1
        # map_f_warehouse_2
        # map_f_now\

        #
        self.ids = [i+1 for i in range(self.robot_count)]

        # start time
        if self.ts is None:
            self.ts = [i*2 for i in range(self.robot_count)]

    def map1(self):

        # area
        lim = 26
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = lim
        self.y_max = lim

        # obstacles
        xc1 = [3, 3, 3, 5, 5, 5, 7, 7, 7, 9, 9, 9, 11, 11, 11]
        yc1 = [3, 4, 5, 3, 4, 5, 3, 4, 5, 3, 4, 5, 3, 4, 5]

        xc2 = xc1*4
        yc2 = yc1 + [y+6 for y in yc1] + \
            [y+11 for y in yc1] + [y+16 for y in yc1]

        xc3 = [x+12 for x in xc2]
        yc3 = yc2

        self.x_obst = xc2 + xc3
        self.y_obst = yc2 + yc3

        # robots
        self.robot_count = 4
        self.heading = [0, 0, 0, 0]
        self.xs = [14, 11, 5, 1]
        self.ys = [11, 13, 7, 1]
        self.xt = [14, 20, 1, 20]
        self.yt = [17, 13, 12, 20]

    def map1_2(self):

        # area
        lim = 20
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = 20
        self.y_max = lim

        # obstacles
        xc1 = [1, 1, 2, 2, 3, 3, 5, 5, 6, 6, 7, 7]
        yc1 = [3, 5, 3, 5, 3, 5, 3, 5, 3, 5, 3, 5]

        xc2 = xc1*3
        yc2 = yc1 + [y+6 for y in yc1] + \
            [y+12 for y in yc1]

        xc3 = [x+12 for x in xc2]
        yc3 = yc2

        xc4 = [9, 9, 9, 11, 11, 11]
        yc4 = [4, 5, 6, 4, 5, 6]

        xc44 = xc4*3
        yc44 = yc4 + [y+5 for y in yc4] + [y+10 for y in yc4]

        xc5 = [10, 10, 10]
        yc5 = [9, 10, 11]

        self.x_obst = xc2 + xc3 + xc44 + xc5
        self.y_obst = yc2 + yc3 + yc44 + yc5

        # robots
        self.robot_count = 5
        self.heading = [0, 0, 0, 0, 0, 0]
        self.xs = [2, 18, 18, 11, 6, 13]
        self.ys = [4, 4, 10, 1, 10, 1]
        self.xt = [18, 2, 6, 8, 15, 12]
        self.yt = [16, 16, 6, 19, 6, 19]

    def map2(self):

        # area
        lim = 28
        self.lim = lim
        self.x_min = 1
        self.y_min = 1
        self.x_max = lim
        self.y_max = lim

        # obstacles
        xc1 = [3, 3, 3, 5, 5, 5, 7, 7, 7, 9, 9, 9, 11, 11, 11]
        yc1 = [3, 4, 5, 3, 4, 5, 3, 4, 5, 3, 4, 5, 3, 4, 5]

        xc1 = [x+1 for x in xc1]
        yc1 = [y+1 for y in yc1]

        xc2 = xc1*4
        yc2 = yc1 + [y+6 for y in yc1] + \
            [y+12 for y in yc1] + [y+18 for y in yc1]

        xc3 = [x+12 for x in xc2]
        yc3 = yc2

        self.x_obst = xc2 + xc3
        self.y_obst = yc2 + yc3

        # robots
        self.robot_count = 29
        self.heading = [0 for i in range(self.robot_count)]
        self.xs = [1, 25,  5, 20,  5, 12,  1,  2,  4,  1,  8, 17,  1, 15,
                   2, 24,  6, 21, 25, 10,  4, 10, 17, 21, 13, 17, 19, 22,  1]
        self.ys = [4,  4,  7,  1,  1,  1, 14, 19, 19, 16,  1,  1, 11,  4,
                   1,  1,  9,  4, 18,  1,  1,  9,  4,  9,  1,  9,  9,  1, 21]
        self.xt = [21,  4,  1,  5, 21, 12, 12, 24, 21, 25,  8, 17, 24,  6,
                   25,  1, 17,  6, 10, 10,  4, 24, 15, 17, 13, 15, 11,  6, 23]
        self.yt = [14, 14, 12, 23, 23, 25, 19, 19, 19, 16, 25, 24, 14, 19,
                   23, 24, 14, 14, 14, 19, 25,  9, 23, 19, 23, 19, 23, 25, 11]

    def map3(self):

        # area
        lim = 13
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = lim
        self.y_max = lim

        # obstacles
        xc1 = [3, 3, 5, 5, 7, 7, 9, 9, 11, 11]
        yc1 = [3, 5, 3, 5, 3, 5, 3, 5, 3, 5]

        xc2 = xc1*2
        yc2 = yc1 + [y+6 for y in yc1]

        self.x_obst = xc2
        self.y_obst = yc2

        # robots
        self.robot_count = 1
        self.heading = [0.0]
        self.xs = [0]
        self.ys = [0]
        self.xt = [1]
        self.yt = [6]

    def map4(self):

        # area
        lim = 13
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = lim
        self.y_max = lim

        # obstacles
        xc1 = [3, 3, 5, 5, 7, 7, 9, 9, 11, 11]
        yc1 = [3, 5, 3, 5, 3, 5, 3, 5, 3, 5]

        xc2 = xc1*2
        yc2 = yc1 + [y+6 for y in yc1]

        self.x_obst = xc2
        self.y_obst = yc2

        # robots
        self.robot_count = 4
        self.heading = [0.0, 0.0, 0.0, 0.0]
        self.xs = [1, 12, 10, 4]
        self.ys = [3, 10, 1, 12]
        self.xt = [10, 4, 4, 10]
        self.yt = [10, 4, 10, 4]

    def map5(self):

        # area
        lim = 13
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = lim
        self.y_max = lim

        # obstacles
        xc1 = [3, 3, 5, 5, 7, 7, 9, 9, 11, 11]
        yc1 = [3, 5, 3, 5, 3, 5, 3, 5, 3, 5]

        xc2 = xc1*2
        yc2 = yc1 + [y+6 for y in yc1]

        self.x_obst = xc2
        self.y_obst = yc2

        # robots
        self.robot_count = 4
        self.heading = [0.0, 0.0, 0.0, 0.0]
        self.xs = [1, 11, 10, 4]
        self.ys = [3, 8, 1, 12]
        self.xt = [10, 4, 4, 10]
        self.yt = [10, 4, 10, 4]

    def map_ware1(self):
        # area
        lim = 13
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = 42
        self.y_max = 18

        # obstacles
        xc1 = [3, 4, 5, 6, 7, 8]
        yc1 = [2 for i in xc1] + [3 for i in xc1]
        xc1 = xc1*2

        xc2 = xc1 + [x+8 for x in xc1] + [x+16 for x in xc1] + \
            [x+24 for x in xc1] + [x+32 for x in xc1]
        yc2 = yc1*5

        xc3 = xc2*3
        yc3 = [y+4 for y in yc2] + [y+8 for y in yc2] + [y+12 for y in yc2]

        self.x_obst = xc2 + xc3
        self.y_obst = yc2 + yc3

        # robots
        self.robot_count = 1

        # robots
        robot_count = 1
        self.ids = list(range(1, robot_count+1))
        self.heading = [0.0]
        self.xs = [1]
        self.ys = [1]
        self.xt = [1]
        self.yt = [10]

    def map7(self):

        # area
        lim = 21
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = 26
        self.y_max = lim

        # obstacles
        xc1 = [3, 3, 3, 5, 5, 5, 7, 7, 7, 9, 9, 9, 11, 11, 11]
        yc1 = [3, 4, 5, 3, 4, 5, 3, 4, 5, 3, 4, 5, 3, 4, 5]

        xc2 = xc1*3
        yc2 = yc1 + [y+6 for y in yc1] + \
            [y+11 for y in yc1]  # + [y+16 for y in yc1]

        xc3 = [x+12 for x in xc2]
        yc3 = yc2

        self.x_obst = xc2 + xc3
        self.y_obst = yc2 + yc3

        # robots
        self.robot_count = 8
        self.heading = [0, 0, 0, 0, 0, 0, 0, 0]
        self.xs = [1, 3, 5, 7, 1, 3, 5, 7]
        self.ys = [1, 1, 1, 1, 17, 17, 17, 17]
        self.xt = [16, 18, 20, 22, 17, 19, 21, 23]
        self.yt = [15, 15, 15, 15, 1, 1, 1, 1]
        self.ts = [i*4 for i in range(self.robot_count)]

    def map_to_json(self):
        """l: 16, with 20% obstacles, random
        Based on OD Paper
        """

        #
        self.method = "node"  # coords

        # area
        lim = 16
        self.lim = lim
        self.x_min = 1
        self.y_min = 1
        self.x_max = lim
        self.y_max = lim
        self.nx = self.x_max - self.x_min + 1
        self.ny = self.y_max - self.y_min + 1
        self.node_count = self.nx*self.ny  # 1024

        #
        rnd_inds = np.random.permutation(self.node_count)
        rnd_inds = [int(r) for r in rnd_inds]

        # obstacles
        obst_count = int(.4 * self.node_count)
        self.obst_nodes = [rnd_inds[i] for i in range(obst_count)]

        # robots
        robot_count = int((self.node_count-obst_count)/2) - 1
        self.robot_count = robot_count
        self.heading = [0.0 for i in range(robot_count)]
        self.s_nodes = [rnd_inds[i]
                        for i in range(obst_count, obst_count+robot_count)]
        self.g_nodes = [rnd_inds[i] for i in range(
            obst_count+robot_count, obst_count+2*robot_count)]

        # save model as json file
        self.ind = 1
        name = "model_16x16_i" + str(self.ind) + ".json"
        model_path = "/home/morteza/mo_ws/src/mr_guidance/mrpp_dsl/Data/Models/Models_16x16_obst20_1"
        model_name = os.path.join(model_path, name)
        with open(model_name, "w") as f:
            json.dump(self.__dict__, f)

    def from_json(self):

        nr = self.nr

        if self.settings.simple_case:
            c_model_path = self.settings.simple_model_path
        else:
            model_base_path = os.path.join(
                self.settings.model_path, self.settings.model_folder_name)
            model_base_path = os.path.join(
                model_base_path, self.settings.model_base_name)
            c_model_path = model_base_path + \
                str(self.settings.model_ind) + ".json"

        with open(c_model_path, "r") as f:
            model = json.load(f)

        #
        self.method = model["method"]

        self.lim = model["lim"]
        self.x_min = model["x_min"]
        self.y_min = model["y_min"]
        self.x_max = model["x_max"]
        self.y_max = model["y_max"]

        self.obst_count = model["obst_count"]
        self.robot_count = nr  # model["robot_count"]
        self.heading = model["heading"][:nr+1]

        if self.method == "coords":
            self.x_obst = model["x_obst"]
            self.y_obst = model["y_obst"]
            self.xs = model["xs"][:nr+1]
            self.ys = model["ys"][:nr+1]
            self.xt = model["xt"][:nr+1]
            self.yt = model["yt"][:nr+1]
        elif self.method == "node":
            self.obst_nodes = model["obst_nodes"]
            self.s_nodes = model["s_nodes"][:nr+1]
            self.g_nodes = model["g_nodes"][:nr+1]

        for i in range(nr+1, nr+8):  # len(model["s_nodes"])
            if i in [nr+4, nr+5]:
                continue
            g = Goals(model["g_nodes"][i+1])
            self.goals.append(g)


# =============================================================================

    def map_f_11(self):
        # area
        lim = 13
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = lim
        self.y_max = lim

        # obstacles
        xc1 = [3, 3, 5, 5, 7, 7, 9, 9, 11, 11]
        yc1 = [3, 5, 3, 5, 3, 5, 3, 5, 3, 5]

        xc2 = xc1*2
        yc2 = yc1 + [y+6 for y in yc1]

        self.x_obst = xc2
        self.y_obst = yc2

        # robots
        robot_count = 14
        self.robot_count = robot_count
        self.ids = list(range(1, robot_count+1))
        self.heading = [0.0 for i in range(robot_count)]
        self.xs = [1, 12, 10, 4, 12, 1, 6, 1, 10, 1, 8, 3, 4, 6]
        self.ys = [3, 10, 1, 12, 6, 8, 10, 6, 9, 12, 11, 1, 5, 4]
        self.xt = [10, 4, 4, 10, 3, 10, 6, 7, 1, 5, 2, 10, 5, 8]
        self.yt = [10, 4, 10, 4, 8, 7, 5, 7, 7, 8, 1, 13, 7, 7]

    def map_f_test_visualize(self):
        # area
        lim = 13
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = lim
        self.y_max = lim

        # obstacles
        xc1 = [3, 3, 5, 5, 7, 7, 9, 9, 11, 11]
        yc1 = [3, 5, 3, 5, 3, 5, 3, 5, 3, 5]

        xc2 = xc1*2
        yc2 = yc1 + [y+6 for y in yc1]

        self.x_obst = xc2
        self.y_obst = yc2

        # robots
        robot_count = 4
        self.robot_count = robot_count
        self.ids = list(range(1, robot_count+1))
        self.heading = [0.0, 0.0, 0.0, 0.0]
        self.xs = [0, 12, 10, 3]
        self.ys = [7, 7, 1, 12]
        self.xt = [10, 4, 4, 10]
        self.yt = [10, 4, 10, 4]

    def map_f_warehouse_1(self):
        # area
        lim = 13
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = 42
        self.y_max = 18

        # obstacles
        xc1 = [3, 4, 5, 6, 7, 8]
        yc1 = [2 for i in xc1] + [3 for i in xc1]
        xc1 = xc1*2

        xc2 = xc1 + [x+8 for x in xc1] + [x+16 for x in xc1] + \
            [x+24 for x in xc1] + [x+32 for x in xc1]
        yc2 = yc1*5

        xc3 = xc2*3
        yc3 = [y+4 for y in yc2] + [y+8 for y in yc2] + [y+12 for y in yc2]

        self.x_obst = xc2 + xc3
        self.y_obst = yc2 + yc3

        # robots
        robot_count = 1
        self.robot_count = robot_count
        self.ids = list(range(1, robot_count+1))
        self.heading = [0.0]
        self.xs = [1]
        self.ys = [1]
        self.xt = [1]
        self.yt = [10]

    def map_f_warehouse_2(self):
        # area
        lim = 13
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = 42
        self.y_max = 18

        # obstacles
        xc1 = [3, 4, 5, 6, 7, 8]
        yc1 = [2 for i in xc1] + [3 for i in xc1]
        xc1 = xc1*2

        xc2 = xc1 + [x+8 for x in xc1] + [x+16 for x in xc1] + \
            [x+24 for x in xc1] + [x+32 for x in xc1]
        yc2 = yc1*5

        xc3 = xc2*3
        yc3 = [y+4 for y in yc2] + [y+8 for y in yc2] + [y+12 for y in yc2]

        self.x_obst = xc2 + xc3
        self.y_obst = yc2 + yc3

        # robots
        robot_count = 20
        self.robot_count = robot_count
        self.ids = list(range(1, robot_count+1))
        self.heading = [0.0]
        self.xs = []
        self.ys = []
        self.xt = []
        self.yt = []

    def map_f_now(self):
        # area
        lim = 13
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = 42
        self.y_max = 18

        # obstacles
        xc1 = [3, 4, 5, 6, 7, 8]
        yc1 = [2 for i in xc1] + [3 for i in xc1]
        xc1 = xc1*2

        xc2 = xc1 + [x+8 for x in xc1] + [x+16 for x in xc1] + \
            [x+24 for x in xc1] + [x+32 for x in xc1]
        yc2 = yc1*5

        xc3 = xc2*3
        yc3 = [y+4 for y in yc2] + [y+8 for y in yc2] + [y+12 for y in yc2]

        self.x_obst = xc2 + xc3
        self.y_obst = yc2 + yc3

        # robots
        robot_count = 10
        self.robot_count = robot_count
        self.ids = list(range(1, robot_count+1))
        self.heading = [0.0]
        self.xs = []
        self.ys = []
        self.xt = []
        self.yt = []


if __name__ == "__main__":
    m = ModelInputs()
