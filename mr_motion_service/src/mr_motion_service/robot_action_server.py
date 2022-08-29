#! /usr/bin/env python3

# pyright: reportMissingImports=false
from math import ceil
from test import test

import rospy
import actionlib
import numpy as np
from parameters import Params
from nav_msgs.msg import Odometry
from mr_utils import TopNode, Open
from motion_planning import MotionPlanning
from tf.transformations import euler_from_quaternion
from mr_motion_service.msg import InitaRobotAction, InitaRobotResult, InitaRobotFeedback

# ************************************************************************** #


class InitRobotAcion(object):

    def __init__(self, model, gv, robot, ulist):

        # setting *****************
        self.use_odom = True

        # attributes
        self.robot = robot

        # shared data
        self.gv = gv
        self.model = model
        self.ulist = ulist

        # parameters
        name_s = '/r' + str(robot.id)
        action_params = Params()
        action_params.set_name_space(name_s)
        self.action_params = action_params

        # shutdown hook
        rospy.on_shutdown(self.shutdown)

        # action: /r#/motion_action
        self._result = InitaRobotResult()
        self._feedback = InitaRobotFeedback()
        self.action_name = action_params.action_name
        self._as = actionlib.SimpleActionServer(
            self.action_name, InitaRobotAction, self.goal_callback, False)
        self._as.start()

    # **********************    Main call back    ****************************** #

    def goal_callback(self, goal):
        # goal received
        self.robot.xt = goal.xt
        self.robot.yt = goal.yt

        # get robots initial odom - start state
        if self.use_odom:
            self.get_odom()

        # create robot
        self.create_robot()

        # initialize
        self.initialize()

        # motion planning   #%%%%%%%%%%%%%%%%%%%%%
        MotionPlanning(self.model, self.gv, self.open, self.robot, self.ulist)

        # result
        self._result.goal_node = self.robot.goal_node
        self._result.start_node = self.robot.start_node
        success = True

        if success:
            rospy.loginfo('%s: Succeeded' % self.action_name)
            self._as.set_succeeded(self._result)

    # ************************************************************************** #

    def create_robot(self):
        self.robot.start_node = (self.robot.ys - self.model.map.y_min)*(self.model.map.nx) + \
            self.robot.xs+abs(self.model.map.x_min)
        self.robot.goal_node = (self.robot.yt - self.model.map.y_min)*(self.model.map.nx) + \
            self.robot.xt+abs(self.model.map.x_min)

        self.robot.km = 0
        self.robot.times = [0]
        self.robot.csp_flag = True
        self.robot.actions = ['wait']
        self.robot.dirs = [self.robot.heading]
        self.robot.s_goal = self.robot.goal_node
        self.robot.s_last = self.robot.start_node
        self.robot.path = [self.robot.start_node]       # traversed path
        self.robot.pred_path = [self.robot.start_node]  # planned path
        self.robot.G = np.inf*np.ones(self.model.nodes.count)
        self.robot.RHS = np.inf*np.ones(self.model.nodes.count)
        self.robot.RHS[self.robot.goal_node] = 0
        self.robot.start = {
            'node': self.robot.start_node, 'key': np.inf*np.ones(2)}
        # reserved path for traverse
        self.robot.res_path = [self.robot.start_node]

    def initialize(self):
        self.gv.GV[self.robot.start_node] = self.robot.id
        top_node = TopNode(self.robot, self.model.dist_type2)
        self.open = Open(top_node)

    def get_odom(self):
        topic_msg = None
        rospy.loginfo(self.action_name + ", getting topic ...")
        while topic_msg is None:
            try:
                topic_msg = rospy.wait_for_message(
                    self.action_params.lis_topic, Odometry, timeout=3.0)
                rospy.logdebug(self.action_name +
                               ", current topic is ready.")
            except:
                rospy.loginfo(self.action_name +
                              ", current topic is not ready yet, retrying ...")
        odom = topic_msg
        quaternion = odom.pose.pose.orientation
        orientation = euler_from_quaternion(
            [quaternion.x, quaternion.y, quaternion.z, quaternion.w])
        orientation = orientation[2]
        position = odom.pose.pose.position
        self.robot.xs = np.floor(position.x/self.model.path_unit)
        self.robot.ys = np.floor(position.y/self.model.path_unit)
        self.robot.heading = round(orientation, 2)

    def shutdown(self):
        print(self.action_name + ': shutting down, from MoveAction')
        rospy.sleep(1)
