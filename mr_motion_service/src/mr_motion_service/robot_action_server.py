#! /usr/bin/env python3

# pyright: reportMissingImports=false

import rospy
import actionlib
import numpy as np
from parameters import Params
from nav_msgs.msg import Odometry
from mrpp_dsl.distance import distance
from pp.motion_planning import MotionPlanning #
from tf.transformations import euler_from_quaternion
from mr_motion_service.msg import InitaRobotAction, InitaRobotResult, InitaRobotFeedback


class TopNode(object):
    def __init__(self, robot, dist_type2):
        self.node = robot.goal_node
        self.h_cost = distance(
            robot.xs, robot.ys, robot.xt, robot.yt, dist_type2)
        self.key = [self.h_cost, 0]
        self.ind = 0


class Open(object):
    def __init__(self, top_node):
        self.list = [top_node]
        self.count = 1

# ************************************************************************** #


class InitRobotAcion(object):

    def __init__(self, model, gv, robot, ulist_obj):

        # setting *****************
        self.use_odom = True

        # attributes
        self.id = robot.id
        self.xs = robot.xs
        self.ys = robot.ys
        self.xt = robot.xt
        self.yt = robot.yt
        self.robot = robot
        self.name = robot.name
        self.heading = robot.heading

        # shared data
        self.gv = gv
        self.model = model
        self.ulist = ulist_obj

        # parameters
        name_s = '/r' + str(self.id)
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
        self.xt = goal.xt
        self.yt = goal.yt

        # get robots initial odom - start state
        if self.use_odom:
            self.get_odom()

        # create robot
        self.create_robot()
        self.modify_robot()

        # initialize
        self.initialize()

        # motion planning   #%%%%%%%%%%%%%%%%%%%%%
        MotionPlanning(self)

        # result
        self._result.goal_node = self.goal_node
        self._result.start_node = self.start_node
        success = True

        if success:
            rospy.loginfo('%s: Succeeded' % self.action_name)
            self._as.set_succeeded(self._result)

    # ************************************************************************** #

    def create_robot(self):
        self.start_node = (self.ys - self.model.map.y_min)*(self.model.map.nx) + \
            self.xs+abs(self.model.map.x_min)
        self.goal_node = (self.yt - self.model.map.y_min)*(self.model.map.nx) + \
            self.xt+abs(self.model.map.x_min)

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

    def modify_robot(self):
        self.robot.xs = self.xs
        self.robot.ys = self.ys
        self.robot.xt = self.xt
        self.robot.yt = self.yt
        self.robot.heading = self.heading
        self.start_node = (self.ys - self.model.map.y_min)*(self.model.map.nx) + \
            self.xs+abs(self.model.map.x_min)
        self.goal_node = (self.yt - self.model.map.y_min)*(self.model.map.nx) + \
            self.xt+abs(self.model.map.x_min)
        self.robot.goal_node = self.goal_node
        self.robot.start_node = self.start_node

    def initialize(self):
        self.gv.GV[self.start_node] = self.id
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
        self.xs = round(position.x/self.model.path_unit)
        self.ys = round(position.y/self.model.path_unit)
        self.heading = round(orientation, 2)

    def shutdown(self):
        print(self.action_name + ': shutting down, from MoveAction')
        rospy.sleep(1)
