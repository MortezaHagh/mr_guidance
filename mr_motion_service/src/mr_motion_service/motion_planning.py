#! /usr/bin/env python3

# pyright: reportMissingImports=false

# from mrpp_dsl.final_path import Path
import numpy as np
from time import sleep
from mrpp_dsl.distance import distance
from update_vertex import update_vertex
from mrpp_dsl.turn_cost import turn_cost
from waypoint_track import WayPointsTrack
from compute_shortest_path import compute_shortest_path

class PathData(object):
    def __init__(self):
        self.heading = []
        self.res_path = []

    def add_data(self):
        self.heading.append([])
        self.res_path.append([])


class MotionPlanning(object):
    def __init__(self, model, gv, open, robot, up_list, action_params):

        # attributes
        self.gv = gv
        self.open = open
        self.model = model
        self.robot = robot
        self.up_list = up_list
        self.action_params = action_params

        self.success = False        # in path planning
        self.pp_complete = False    # in path planning

        # path data obj
        self.pd_obj = PathData()

        # waypoint track object
        wp = WayPointsTrack(self.action_params)

        while not self.pp_complete and not wp.is_reached and not wp.failure:
            
            # path planning: adapted_dstarlite
            if not self.pp_complete and wp.plan_flag:
                self.adapted_dstarlite()

                # pass the plan to motion
                if self.success:
                    wp.add_path(self.pd_obj.res_path[-1])
                else: 
                    sleep(1)

                # motion planning

        self.is_reached = True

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
            nodes = [self.robot.start['node']]
            self.gv.GV[self.robot.start['node']] = self.robot.id
            self.update_data(nodes)

            # wait
            self.success = False
            return

        sn = self.robot.start['node']
        self.pd_obj.add_data()
        nodes = [sn]
        while len(nodes) < self.model.pred_len:

            # candids for new start node
            succ = self.model.successors[sn]
            succ_ind = [i for i, n in enumerate(
                succ) if self.gv.GV[n] in [0, self.robot.id]]
            candids = succ[succ_ind]

            # next node
            succ_c = self.model.succ_cost[sn][succ_ind]
            succ_g = np.array(self.robot.G[candids])
            c1 = succ_c+succ_g

            # tiebreaking value
            dtheta = turn_cost(sn, candids, self.model, self.robot.heading)
            if self.model.expand_method == 'random':
                tie_breaker = np.random.rand(len(candids))
            elif self.model.expand_method == 'heading':
                tie_breaker = np.abs(dtheta)

            c2 = [tie_breaker, c1]
            inds = np.lexsort(c2)
            dtheta = dtheta[inds[0]]
            self.robot.heading = self.robot.heading + dtheta

            # actions
            sn = candids[inds[0]]
            nodes.append(sn)

            if len(self.pd_obj.res_path[-1]) < self.model.res_len:
                self.pd_obj.res_path[-1].append(sn)
                self.pd_obj.heading[-1].append([self.robot.heading])

            #
            if sn == self.robot.goal_node:
                self.pp_complete = True
                break

        # update km and s_last and start
        self.robot.start['node'] = sn
        slx = self.model.nodes.x[self.robot.s_last]
        sly = self.model.nodes.y[self.robot.s_last]
        x = self.model.nodes.x[self.robot.start['node']]
        y = self.model.nodes.y[self.robot.start['node']]
        self.robot.km = self.robot.km + \
            distance(x, y, slx, sly, self.model.dist_type)
        self.robot.s_last = self.robot.start['node']

        # update GV of new path
        for node in nodes:
            self.gv.GV[node] = self.robot.id

        # update data
        self.update_data(nodes)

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
