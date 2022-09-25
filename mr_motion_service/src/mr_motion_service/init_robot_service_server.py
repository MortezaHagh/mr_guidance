#! /usr/bin/env python

# pyright: reportMissingImports=false

import rospy
import numpy as np
from update_vector_srv import UpdateVectorSrv
from gv_update_service import GVUpdateService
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
        self.mission = False
        self.csp_flag = True
        self.res_path = []
        self.s_goal = self.goal_node
        self.s_last = self.start_node
        self.pred_path = [self.start_node]  # planned path
        self.G = np.inf*np.ones(model.nodes.count)
        self.RHS = np.inf*np.ones(model.nodes.count)
        self.RHS[self.goal_node] = 0
        self.start = {'node': self.start_node, 'key': np.inf*np.ones(2)}
        

    # -------------------------------- InitRobotService -------------------------- #


class InitRobotService(object):
    def __init__(self, model, gv_obj):

        # all robots
        self.robots = []
        self.robots_id = []
        self.robot_count = 0
        self.up_vector_common = "/update_vector"

        # shared data
        self.gv = gv_obj
        self.model = model
        self.uplist_obj = UpdateList()  # update list

        # update list for environment change
        self.uplist_obj.add2list(-1)

        # GV update service server
        gv_srv_name = "/update_GV"
        print("Initializing GV Update Service Server ... ")
        self.gv_update_srv = GVUpdateService(
            gv_srv_name, self.up_vector_common)

        # init_robot_srv Service Server
        init_robot_srv_name = "/init_robot_srv"
        self.robot_srv = rospy.Service(
            init_robot_srv_name, InitRobot, self.robot_srv_callback)
        print("Central Service Server (init_robot_srv) is created. ")

    # -------------------------------- robot_srv_callback -------------------------- #

    def robot_srv_callback(self, req):

        print("Central Service (init_robot_srv) is called. id: " + str(req.id))

        # request
        id = req.id
        xs = req.xs
        ys = req.ys
        xt = req.xt
        yt = req.yt
        name = req.name
        ns = "/r"+str(id)
        heading = np.deg2rad(req.theta)

        self.uplist_obj.add2list(id)  # update list of robot
        robot = Robot(self.model, xs, ys, id, name,
                      heading, xt, yt)  # robot object

        # update robotic system data
        self.robot_count += 1
        self.model.robot_count += 1
        self.robots_id.append(id)
        self.robots.append(robot)

        # create update_vector service for robot --------------------
        upvector_srv_name = ns + self.up_vector_common
        print(ns + ": Initializing update vector service: (" +
              upvector_srv_name + ") ... ")
        UpdateVectorSrv(id, ns, upvector_srv_name, self.model, self.gv, robot)

        # add robot to GV update service
        self.gv_update_srv.add_robot(id, ns)

        # motion_action action **************** ------------------------
        print(ns + ": Creating Initial Robot Action: " +
              ns + "/motion_action ...")
        InitRobotAcion(self.model, self.gv, robot, self.uplist_obj)

        # service responce
        resp = InitRobotResponse()
        resp.success = True
        resp.id = id

        return resp
