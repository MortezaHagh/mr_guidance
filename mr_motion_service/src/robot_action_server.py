#! /usr/bin/env python3

import rospy
import actionlib
import numpy as np
from parameters import Params
from mr_motion_service.msg import InitaRobotAction, InitaRobotResult, InitaRobotFeedback


class InitRobotAcion(object):

    def __init__(self, model, gv, robot):

        #
        self.gv = gv
        self.id = robot.id
        self.xs = robot.xs
        self.ys = robot.ys
        self.xt = robot.xt
        self.yt = robot.yt
        self.robot = robot
        self.model = model
        self.name = robot.name
        self.heading = np.deg2rad(robot.theta)

        # create robot
        self.create_robot()

        # parameters
        name_s = '/r' + str(self.id)
        action_params = Params()
        action_params.set_name_space(name_s)

        # shutdown hook
        rospy.on_shutdown(self.shutdown)

        # initialize

        # action
        self._result = InitaRobotResult()
        self._feedback = InitaRobotFeedback()
        self.action_name = action_params.action_name

        self._as = actionlib.SimpleActionServer(
            self.action_name, InitaRobotAction, self.goal_callback, False)
        self._as.start()

    def goal_callback(self, goal):
        #
        xt = goal.xt
        yt = goal.yt
        inputs = [xt, yt]
        self.start_node = (self.ys - self.model.map.y_min)*(self.model.map.nx) + \
            self.xs+abs(self.model.map.x_min)
        self.goal_node = (yt - self.model.map.y_min)*(self.model.map.nx) + \
            xt+abs(self.model.map.x_min)

        #

        # result
        self._result.goal_node = self.goal_node
        self._result.start_node = self.start_node
        success = True

        if success:
            rospy.loginfo('%s: Succeeded' % self.action_name)
            self._as.set_succeeded(self._result)

    def create_robot(self):

        self.start_node = (self.ys - self.model.map.y_min)*(self.model.map.nx) + \
            self.xs+abs(self.model.map.x_min)
        self.goal_node = (self.yt - self.model.map.y_min)*(self.model.map.nx) + \
            self.xt+abs(self.model.map.x_min)
        self.robot.goal_node = self.goal_node
        self.robot.start_node = self.start_node

        self.km = 0
        self.times = [0]
        self.csp_flag = True
        self.actions = ['wait']
        self.dirs = [self.heading]
        self.s_goal = self.goal_node
        self.s_last = self.start_node
        self.path = [self.start_node]       # traversed path
        self.pred_path = [self.start_node]  # planned path
        self.G = np.inf*np.ones(self.model.nodes.count)
        self.RHS = np.inf*np.ones(self.model.nodes.count)
        self.RHS[self.goal_node] = 0
        self.start = {'node': self.start_node, 'key': np.inf*np.ones(2)}
        self.res_path = [self.start_node]  # reserved path for traverse

    def shutdown(self):
        print(self.action_name + ': shutting down, from MoveAction')
        rospy.sleep(1)
