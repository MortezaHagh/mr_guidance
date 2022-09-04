#! /usr/bin/env python

# pyright: reportMissingImports=false

import rospy
import numpy as np
from mr_utils import TopNode
from mrpp_dsl.distance import distance
from mr_motion_service.srv import UpdateVector, UpdateVectorResponse


class UpdateVectorSrv(object):
    def __init__(self, id, ns, name, model, gv, robot):

        # attributes ns+"/update_vector"
        self.id = id
        self.ns = ns
        self.gv = gv
        self.model = model
        self.robot = robot
        self.srv_name = name

        # service server
        self.service = rospy.Service(
            self.srv_name, UpdateVector, self.service_callback)
        print(ns + ": update vector Service Server (" + name + ") is created. ")

    # -----------------------------------  service_callback ----------------------------------- #
    def service_callback(self, req):
        print(self.ns, self.srv_name + " is called.")

        nodes = req.nodes
        res = UpdateVectorResponse()

        if not self.robot.mission:
            res.success = True
            return res

        for node in nodes:
            if node != self.robot.goal_node:
                if self.gv.GV[node] in [0, self.robot.id]:
                    succ = self.model.successors[node]
                    succ_ind = [i for i, n in enumerate(
                        succ) if self.gv.GV[n] in [0, self.robot.id]]
                    if not succ_ind == []:
                        succ_ind = np.array(succ_ind)
                        succ_c = np.array(self.model.succ_cost[node])
                        succ_c = succ_c[succ_ind]
                        succ_g = np.array(self.robot.G[succ])
                        succ_g = succ_g[succ_ind]
                        self.robot.RHS[node] = min(succ_g+succ_c)
                    else:
                        self.robot.RHS[node] = np.inf
                else:
                    self.robot.RHS[node] = np.inf

            open_nodes = [op.node for op in self.robot.open.list]
            if node in open_nodes:
                ind = open_nodes.index(node)
                self.robot.open.list.pop(ind)
                self.robot.open.count -= 1

            if self.robot.G[node] != self.robot.RHS[node]:
                self.robot.open.count += 1
                op = TopNode(self.robot, self.model.dist_type2)
                op.node = node
                x = self.model.nodes.x[node]
                y = self.model.nodes.y[node]
                sx = self.model.nodes.x[self.robot.start['node']]
                sy = self.model.nodes.y[self.robot.start['node']]
                op.h_cost = distance(sx, sy, x, y, self.model.dist_type2)
                c = min(self.robot.G[node], self.robot.RHS[node])
                op.key = [c+self.robot.km+op.h_cost, c]
                op.ind = self.robot. open.count
                self.robot.open.list.append(op)

        res.success = True
        return res
