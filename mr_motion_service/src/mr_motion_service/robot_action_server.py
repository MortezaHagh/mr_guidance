#! /usr/bin/env python

# pyright: reportMissingImports=false

import rospy
import actionlib
import numpy as np
from parameters import Params
from nav_msgs.msg import Odometry
from mr_utils import TopNode, Open
from motion_planning import MotionPlanning
from tf.transformations import euler_from_quaternion
from mr_motion_service.msg import InitaRobotAction, InitaRobotResult, InitaRobotFeedback
from waypoint_track import WayPointsTrack
from mr_motion_service.msg import ppath, ppoint
from geometry_msgs.msg import Point


class InitRobotAcion(object):

    def __init__(self, model, gv, robot):

        self.counter = 0

        # preallocation
        self.x = []
        self.y = []
        self.z = []
        self.time = {"start": 0, "end": 0, "operation": 0}
        self.time1 = []
        self.time2 = []
        self.task_count = 0

        # setting
        self.use_odom = True

        # attributes
        self.robot = robot

        # shared data
        self.gv = gv
        self.model = model

        # parameters
        self.name_s = '/r' + str(robot.id)
        action_params = Params()
        action_params.set_name_space(self.name_s)
        self.action_params = action_params

        # waypoint track action object
        self.wpt_ac_name = self.name_s + '/wp_track'
        print(self.name_s, ": Creating Action Server (" + self.wpt_ac_name + ") ... ")
        self.wp = WayPointsTrack(self.action_params)

        rospy.Subscriber(self.name_s+"/xyz", Point, self.xyz_callback)

        # shutdown hook
        rospy.on_shutdown(self.shutdown)

        # action: /r#/motion_action ---------------------------------------
        self._result = InitaRobotResult()
        self._feedback = InitaRobotFeedback()
        self.action_name = action_params.action_name
        self._as = actionlib.SimpleActionServer(self.action_name, InitaRobotAction, self.goal_callback, False)
        self._as.start()
        print(self.name_s + ": Robot Action Server (" + self.action_name + ") has started.")

    # **********************    Main call back    ****************************** #

    def goal_callback(self, goal):

        print(self.name_s + ": Robot Action Server (" + self.action_name + ") is called.")
        self.task_count += 1

        # goal received
        self.robot.xt = goal.xt
        self.robot.yt = goal.yt

        # get robots initial odom - start state
        # if self.use_odom:
        self.get_odom()

        # create robot
        self.update_robot()

        # initialize, GV, Open
        self.initialize()
        self.robot.mission = True

        # start timer
        self.time["start"] = rospy.get_time()
        self.time1.append(rospy.get_time())

        p1 = ppoint()
        p1.x = self.robot.xs*self.model.path_unit
        p1.y = self.robot.ys*self.model.path_unit
        p1.theta = self.robot.heading
        p1.node = self.robot.start_node
        self.wp.set_start(p1, self.counter)
        self.counter += 1

        # motion planning   # --------------------------------------------------------------
        mp = MotionPlanning(self.model, self.gv, self.robot, self.action_params)
        success = mp.is_reached
        # self.x.append(mp.x)
        # self.y.append(mp.y)
        # self.z.append([mp.z])

        del mp

        # time
        self.time["end"] = rospy.get_time()
        self.time["operation"] = round(self.time["end"] - self.time["start"], 2)
        self.time2.append(rospy.get_time())

        try:
            # result
            if success:
                self._result.goal_node = self.robot.goal_node
                self._result.start_node = self.robot.start_node
                rospy.loginfo('%s: Succeeded' % self.action_name)
                self._as.set_succeeded(self._result)
            else:
                rospy.loginfo('%s: Failed' % self.action_name)
                self._as.set_aborted(self._result)
        except:
            print("4444444444")

    # ************************************************************************** #

    def get_odom(self):
        topic_msg = None
        rospy.loginfo(self.action_name + ", getting topic ...")
        while topic_msg is None:
            try:
                topic_msg = rospy.wait_for_message(self.action_params.lis_topic, Odometry, timeout=3.0)
                rospy.logdebug(self.action_name + ", current topic is ready.")
            except:
                rospy.loginfo(self.action_name + ", current topic is not ready yet, retrying ...")
        odom = topic_msg
        quaternion = odom.pose.pose.orientation
        orientation = euler_from_quaternion([quaternion.x, quaternion.y, quaternion.z, quaternion.w])
        orientation = orientation[2]
        position = odom.pose.pose.position
        self.robot.xs = int(np.round(position.x/self.model.path_unit))
        self.robot.ys = int(np.round(position.y/self.model.path_unit))
        self.robot.heading = round(orientation, 2)
        del topic_msg

    def update_robot(self):
        self.robot.start_node = (self.robot.ys - self.model.map.y_min)*(self.model.map.nx) + \
            self.robot.xs+abs(self.model.map.x_min)
        self.robot.goal_node = (self.robot.yt - self.model.map.y_min)*(self.model.map.nx) + \
            self.robot.xt+abs(self.model.map.x_min)

        self.robot.km = 0
        self.robot.res_path = []
        self.robot.csp_flag = True
        self.robot.s_goal = self.robot.goal_node
        self.robot.s_last = self.robot.start_node
        self.robot.pred_path = [self.robot.start_node]  # planned path
        self.robot.G = np.inf*np.ones(self.model.nodes.count)
        self.robot.RHS = np.inf*np.ones(self.model.nodes.count)
        self.robot.RHS[self.robot.goal_node] = 0
        self.robot.start = {'node': self.robot.start_node, 'key': np.inf*np.ones(2)}

    def initialize(self):
        self.gv.GV[self.robot.start_node] = self.robot.id
        top_node = TopNode(self.robot, self.model.dist_type2)
        self.robot.open = Open(top_node)

    def shutdown(self):
        print(self.action_name + ', shutting down, from MoveAction')
        # rospy.sleep(1)

    def xyz_callback(self, msg):
        self.x.append(msg.x)
        self.y.append(msg.y)
        self.z.append(msg.z)
