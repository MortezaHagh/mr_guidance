import time
import numpy as np
from mrpp_dsl.reorder import reorder
from mrpp_dsl.cal_cost import cal_cost
from mrpp_dsl.initialize import initialize
from mrpp_dsl.update_map import update_map
from mrpp_dsl.node_to_dir import node_to_dir
from mrpp_dsl.cal_priority import cal_priority
from mrpp_dsl.node_to_lengs import node_to_lengs
from mrpp_dsl.failure_check import failure_check
from mrpp_dsl.cal_smoothness import cal_smoothness
from mrpp_dsl.adapted_dstarlite import adapted_dstarlite


class Path(object):
    def __init__(self, model, robot):
        # # path summery
        # nodes = np.array(robot.path)
        # inds = np.where(np.diff(nodes) != 0)
        # inds = np.append(inds, len(nodes)-1)
        # self.nodes = nodes[inds]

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
        self.dirs = node_to_dir(self.x, self.y)
        # self.lengs = node_to_lengs(self.x, self.y, model.dist_type)
        self.smoothness = round(cal_smoothness(self.nodes, self.dirs), 1)
        self.length = cal_cost(self.x, self.y)
        self.turns = round(self.smoothness/90, 1)
        self.makespan = len(self.nodes)


def main(model):

    [open, robots, update_list] = initialize(model)

    t = 1
    k = 0
    times = []
    robot_list = [i for i in range(model.robot_count)]
    is_complete = [0 for i in range(model.robot_count)]

    # # multirobot D*Lite PP
    while False in is_complete:

        # prioritize_robot_list
        priority_list = cal_priority(model, robots, robot_list)

        # process time
        t_start = time.process_time()

        # adapted MR DstarLite
        for r in priority_list:
            [model, open[r], robots[r], is_complete[r], update_list] = adapted_dstarlite(
                model, open[r], robots[r], is_complete[r], update_list)

            # update Robot list
            if is_complete[r] == 2:
                robot_list.remove(r)

        # time
        times.append(time.process_time()-t_start)

        # failure check
        t = t+1
        is_failed = failure_check(robots, robot_list, t)
        if is_failed == True:
            if k == 4:
                print("**** failed in path planning for all robots ****")
                break
            else:
                k += 1
        else:
            k = 0

        # # update data based on the environmental changes
        # [model, update_list] = update_map(model, update_list, t)

    # path data
    paths = []
    for robot in robots:
        paths.append(Path(model, robot))

    return paths, times, model.robot_count
