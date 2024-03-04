import time
import numpy as np
from copy import deepcopy
from mrpp_dsl.evaluate import Path
from mrpp_dsl.utils import distance
from mrpp_dsl.update import update_map
from mrpp_dsl.utils import TopNode, Open
from mrpp_dsl.adapted_dstarlite import adapted_dstarlite


class MRPP:
    def __init__(self, model):
        self.model = model
        self.GV = model.GV
        self.initialize()
        self.main()

    def initialize(self):
        self.success = False
        self.open = []
        self.paths = []
        self.robots = []
        self.update_list = []
        self.iters_proc_time = []
        self.end_time = None
        self.start_time = None
        self.proc_times = None
        for robot in self.model.robots:
            self.GV[robot.start_node] = robot.id
            self.robots.append(deepcopy(robot))
            self.update_list.append([])
            # open
            top_node = TopNode()
            top_node.node = robot.goal_node
            top_node.h_cost = distance(robot.xs, robot.ys, robot.xt, robot.yt, self.model.dist_type2)
            top_node.key = [top_node.h_cost+0, 0]
            top_node.ind = 0
            self.open.append(Open(top_node))
        # environment changes
        self.update_list.append([])

    def main(self):

        self.t = 1  # for environment change
        self.k = 0  # for failure check
        iters_proc_time = []  # run time of each iteration
        self.ac_time = 0.00  # action times at the end of each iteration
        robot_list = [i for i in range(self.model.robot_count)]
        self.is_complete = [0 for i in range(self.model.robot_count)]
        self.start_time = time.process_time()

        # # multirobot D*Lite PP
        while 0 in self.is_complete:

            # prioritize_robot_list
            priority_list = self.cal_priority(robot_list)
            # priority_list = cal_priority_time(model, robots, robot_list)

            # loop process time
            t_start = time.process_time()

            # adapted MR DstarLite
            for r in priority_list:
                [self.model, self.open[r], self.robots[r], self.is_complete[r], self.update_list, self.ac_time] = adapted_dstarlite(
                    self.model, self.open[r], self.robots[r], self.is_complete[r], self.update_list, self.ac_time)

                # update Robot list
                if self.is_complete[r] == 2:
                    robot_list.remove(r)

            # loop run time
            iters_proc_time.append(round(time.process_time()-t_start, 3))

            # modify action times
            self.modify_action_times()

            # failure check
            self.t = self.t+1
            is_failed = self.failure_check(robot_list)

            # # update data based on the environmental changes
            # [model, update_list] = update_map(model, update_list, t)

        # end - path data
        self.end_time = time.process_time()
        self.proc_times = round((self.end_time - self.start_time), 4)
        for robot in self.robots:
            self.paths.append(Path(self.model, robot))

    def cal_priority(self, robot_list):
        '''calculate robots priority based on distance'''
        priority_list = []
        dists = np.array([])
        for i in robot_list:
            robot = self.robots[i]
            current_node = robot.path[-1]
            x = self.model.nodes.x[current_node]
            y = self.model.nodes.y[current_node]
            d = distance(x, y, robot.xt, robot.yt, self.model.dist_type)
            dists = np.append(dists, d)
        inds = np.argsort(dists)
        robot_list = np.array(robot_list)
        priority_list = robot_list[inds]
        return priority_list

    def cal_priority_time(self, robot_list):
        priority_list = []
        dists = np.array([])
        for i in robot_list:
            current_node = self.robots[i].path[-1]
            x = self.model.nodes.x[current_node]
            y = self.model.nodes.y[current_node]
            d = distance(x, y, self.robots[i].xt, self.robots[i].yt, self.model.dist_type)
            dists = np.append(dists, d)

        times = [self.robots[i].times[-1] for i in robot_list]
        times = np.array(times)
        m = [dists, times]
        inds = np.lexsort(m)
        robot_list = np.array(robot_list)
        priority_list = robot_list[inds]
        return priority_list

    def modify_action_times(self):
        ac_times = [r.times[-1] for r in self.robots if r.actions[-1] != 'wait']
        if len(ac_times) == 0:
            return

        ac_times = np.array(ac_times)
        sort_time = np.sort(ac_times)
        new_time = sort_time[-1]  # policy min or max
        for r in self.robots:
            if r.actions[-1] == 'wait':
                r.times[-1] = round(new_time, 2)

    def failure_check(self, robot_list):
        is_failed = False
        if self.t < 3 or robot_list == []:
            self.k = 0
            return is_failed

        stop_count = 0
        for r in robot_list:
            if self.robots[r].path[-1] == self.robots[r].path[-2]:
                stop_count += 1

        if stop_count == len(robot_list):
            is_failed = True
            if self.k == 4:
                raise ("\n**** failed in path planning for all robots ****")
            else:
                self.k += 1

        if is_failed:
            self.k += 1
        else:
            self.k = 0

        return is_failed
