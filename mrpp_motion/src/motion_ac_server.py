#!/usr/bin/env python3

import rospy
import actionlib
import numpy as np
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from waypoint_track import WayPointsTrack
from mrpp_motion.msg import MotionAction, MotionResult, MotionFeedback


class MotionActionServer(object):

    def __init__(self, action_params):

        # parameters
        self.action_params = action_params
        self.name_space = action_params.name_space
        self.action_name = action_params.action_name

        # shutdown hook
        rospy.on_shutdown(self.shutdown)

        # start action server
        self._as = actionlib.SimpleActionServer(self.action_name, MotionAction,
                                                execute_cb=self.execute_cb, auto_start=False)
        self._as.start()
        rospy.loginfo(self.action_name + ' Server On')

    def shutdown(self):
        print(self.action_name + ' shutting down, from MoveAction')
        rospy.sleep(1)

    def execute_cb(self, goal):
        success = False

        # get goal data
        poses = goal.poses

        # track client's path by  WayPointsTrack of my_pointop
        # try:
        self.wpt = WayPointsTrack(poses, self.action_params)
        success = True
        # except Exception as e:
        #     print(e)

        # check action service results
        if success:
            self._result = MotionResult()
            self._result.result = self.name_space + " Action finished successfully"
            rospy.loginfo('server, %s: Succeeded' % self.action_name)
            self._as.set_succeeded(self._result)
        else:
            rospy.loginfo('server, %s: Failed' % self.action_name)
