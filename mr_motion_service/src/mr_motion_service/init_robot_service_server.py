#! /usr/bin/env python

# pyright: reportMissingImports=false

import rospy
import numpy as np
from robot_action_server import InitRobotAcion
from mr_motion_service.srv import InitRobot, InitRobotResponse


class UpdateList(object):
    def __init__(self):
        self.ulist = {}

    def add2list(self, id):
        self.ulist[id] = []


class Robot(object):
    def __init__(self, model, xs=0, ys=0, id=0, name="r", heading=0, xt=0, yt=0, goal_node=0, start_node=0):
        self.id = id
        self.xs = xs
        self.ys = ys
        self.xt = xt
        self.yt = yt
        self.name = name
        self.heading = heading
        self.goal_node = goal_node
        self.start_node = start_node

        self.start_node = (self.ys - model.map.y_min)*(model.map.nx) + \
            self.xs+abs(model.map.x_min)
        self.goal_node = (self.yt - model.map.y_min)*(model.map.nx) + \
            self.xt+abs(model.map.x_min)

        self.km = 0
        self.csp_flag = True
        self.s_goal = self.goal_node
        self.s_last = self.start_node
        self.pred_path = [self.start_node]  # planned path
        self.G = np.inf*np.ones(model.nodes.count)
        self.RHS = np.inf*np.ones(model.nodes.count)
        self.RHS[self.goal_node] = 0
        self.start = {'node': self.start_node, 'key': np.inf*np.ones(2)}
        self.res_path = []


class InitRobotService(object):
    def __init__(self, model, gv_obj):

        # all robots
        self.robots = []
        self.robots_id = []
        self.robot_count = 0

        # shared data
        self.gv = gv_obj
        self.model = model
        self.ulist_obj = UpdateList()  # update list

        # update list for environment change
        self.ulist_obj.add2list(-1)

        self.service = rospy.Service(
            "init_robot_srv", InitRobot, self.service_callback)
        print("Central Service Server (init_robot_srv) is created. ")

    def service_callback(self, req):

        print("Central Service (init_robot_srv) is called. id: " + str(req.id))

        # request
        id = req.id
        xs = req.xs
        ys = req.ys
        xt = req.xt
        yt = req.yt
        name = req.name
        heading = np.deg2rad(req.theta)

        self.ulist_obj.add2list(id)  # update list of robot
        robot = Robot(self.model, xs, ys, id, name,
                      heading, xt, yt)  # robot object

        # update robotic system data
        self.robot_count += 1
        self.model.robot_count += 1
        self.robots_id.append(id)
        self.robots.append(robot)

        # action ****************
        print("Creating Initial Robot Action: /r" +
              str(id) + "/motion_action ...")
        InitRobotAcion(self.model, self.gv, robot, self.ulist_obj)

        # service responce
        resp = InitRobotResponse()
        resp.success = True
        resp.id = id

        return resp
