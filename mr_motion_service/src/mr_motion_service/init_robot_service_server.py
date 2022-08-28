#! /usr/bin/env python3

import rospy
import numpy as np
from robot_action_server import InitRobotAcion
from mr_motion_service.srv import InitRobot, InitRobotResponse


class UpdateList(object):
    def __init__(self, id):
        self.ulist = []
        self.id = id


class Robot(object):
    def __init__(self, xs=0, ys=0, id=0, name="r", heading=0, xt=0, yt=0, goal_node=0, start_node=0):
        self.id = id
        self.xs = xs
        self.ys = ys
        self.xt = xt
        self.yt = yt
        self.name = name
        self.heading = heading
        self.goal_node = goal_node
        self.start_node = start_node


class InitRobotService(object):
    def __init__(self, model, gv_obj):

        # all robots
        self.robots = []
        self.robots_id = []
        self.robot_count = 0

        # shared data
        self.gv = gv_obj
        self.model = model
        self.update_list = []

        # update list for environment change
        ulist_obj = UpdateList(-1)
        self.update_list.append(ulist_obj)

        self.service = rospy.Service(
            "init_robot_srv", InitRobot, self.service_callback)

    def service_callback(self, req):
        # request
        id = req.id
        xs = req.xs
        ys = req.ys
        xt = req.xt
        yt = req.yt
        name = req.name
        heading = np.deg2rad(req.theta)

        ulist_obj = UpdateList(id)  # update list of robot
        robot = Robot(xs, ys, id, name, heading, xt, yt)  # robot object

        # action ****************
        InitRobotAcion(self.model, self.gv, robot, ulist_obj)

        # if successful
        # update robotic system data
        self.robot_count += 1
        self.robots_id.append(id)
        self.robots.append(robot)
        self.update_list.append(ulist_obj)

        # service responce
        resp = InitRobotResponse()
        resp.success = True
        resp.id = id

        return resp
