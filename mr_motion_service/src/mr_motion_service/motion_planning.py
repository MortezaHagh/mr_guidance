#! /usr/bin/env python3

# pyright: reportMissingImports=false

# from mrpp_dsl.final_path import Path
import numpy as np
from mrpp_dsl.distance import distance
from update_vertex import update_vertex
from mrpp_dsl.turn_cost import turn_cost
from compute_shortest_path import compute_shortest_path


class PathData(object):
    def __init__(self):
        self.dirs = []
        self.actions = []
        self.res_path = []
        self.plan_flag = True
        self.is_reached = False


class MotionPlanning(object):
    def __init__(self, model, gv, open, robot, up_list):

        # attributes
        self.gv = gv
        self.open = open
        self.model = model
        self.robot = robot
        self.success = False
        self.up_list = up_list

        # path data obj
        self.pd_obj = PathData()

        while self.is_complete != 2 and self.plan_flag == True:
            # adapted_dstarlite
            self.adapted_dstarlite()

    # ************************************************************************** #

    def adapted_dstarlite(self):

        # update
        to_update = []
        for k, v in self.up_list.ulist.items():
            if k == self.robot.id:
                continue
            to_update = list(set(to_update) | set(v))

        # updateVertex
        if to_update != []:
            update_vertex(self.open, self.gv, self.robot,
                          self.model, to_update)

        # compute shortest path
        if self.open.list != []:
            compute_shortest_path(self.open, self.gv, self.robot, self.model)

        # not successful
        if self.robot.csp_flag == False:
            self.robot.actions.append('wait')
            nodes = [self.robot.start['node']]
            self.robot.path.append(nodes[-1])
            self.robot.dirs.append(self.robot.heading)
            self.gv.GV[self.robot.start['node']] = self.robot.id
            self.update_data(nodes)

            #
            self.pd_obj.success = False
            return

        # candids for new start node
        succ = self.model.successors[self.robot.start['node']]
        succ_ind = [i for i, n in enumerate(
            succ) if self.gv.GV[n] in [0, self.robot.id]]
        candids = succ[succ_ind]

        # new start node
        succ_c = self.model.succ_cost[self.robot.start['node']][succ_ind]
        succ_g = np.array(self.robot.G[candids])
        c1 = succ_c+succ_g

        # tiebreaking value
        dtheta = turn_cost(
            self.robot.start['node'], candids, self.model, self.robot.heading)
        if self.model.expand_method == 'random':
            tie_breaker = np.random.rand(len(candids))
        elif self.model.expand_method == 'heading':
            tie_breaker = np.abs(dtheta)

        c2 = [tie_breaker, c1]
        inds = np.lexsort(c2)
        dtheta = dtheta[inds[0]]
        self.robot.heading = self.robot.heading + dtheta

        # actions
        self.pd_obj.success = True
        self.pd_obj.dirs.append([])
        self.pd_obj.actions.apend([])
        self.pd_obj.res_path.append([])

        if not round(dtheta, 4) == 0:
            self.pd_obj.actions[-1].append('turn')
            self.robot.dirs.append(self.robot.heading)
            self.robot.path.append(self.robot.start['node'])
            self.robot.res_path.append(self.robot.start['node'])
            nodes = [self.robot.start['node']]
            k = 1
        else:
            nodes = []
            k = 0

        # new start node and move
        self.robot.actions.append('move')
        self.robot.start['node'] = candids[inds[0]]
        self.robot.path.append(self.robot.start['node'])
        self.robot.dirs.append(self.robot.heading)
        slx = self.model.nodes.x[self.robot.s_last]
        sly = self.model.nodes.y[self.robot.s_last]
        x = self.model.nodes.x[self.robot.start['node']]
        y = self.model.nodes.y[self.robot.start['node']]
        self.robot.res_path.append(self.robot.start['node'])
        self.robot.km = self.robot.km + \
            distance(x, y, slx, sly, self.model.dist_type)

        # reservation
        if self.robot.start['node'] != self.robot.goal_node:
            s = self.robot.start['node']
            nodes.append(s)
            while s != self.robot.goal_node and len(nodes) < (self.model.pred_len+k+1):
                succ = self.model.successors[s]
                succ_ind = [i for i, n in enumerate(
                    succ) if self.gv.GV[n] in [0, self.robot.id]]
                candids = succ[succ_ind]
                succ_c = self.model.succ_cost[s][succ_ind]
                succ_g = np.array(self.robot.G[candids])
                rand_ = np.random.rand(len(candids))
                c1 = succ_c+succ_g
                c2 = [rand_, c1]
                inds = np.lexsort(c2)
                s = candids[inds[0]]
                nodes.append(s)
        else:
            self.is_complete = 1
            nodes.append(self.robot.goal_node)

        # update GV of new path
        for node in nodes:
            self.gv.GV[node] = self.robot.id

        # update data
        self.update_data(nodes)

        #
        self.pd_obj.res_path.append([])
        self.pd_obj.actions.apend("wait")

    # ************************************************************************** #

    def update_data(self, nodes):

        # update pred_path
        for node in self.robot.pred_path:
            if self.gv.GV[node] == self.robot.id:
                self.gv.GV[node] = 0

        # nodes to update for other robots
        update1 = list(set(nodes).symmetric_difference(
            set(self.robot.pred_path)))

        # pred path
        self.robot.pred_path = nodes

        # add predecessors
        neighbors = []
        for i in update1:
            neighbors.extend(self.model.predecessors[i])
        to_update = list(set(update1) | set(neighbors))
        self.up_list.ulist[self.robot.id] = to_update
