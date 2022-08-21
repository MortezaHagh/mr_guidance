#! /usr/bin/env python3

import rospy
import actionlib
from mr_motion_service.msg import InitaRobotAction, InitaRobotResult, InitaRobotFeedback


class InitRobotAcion(object):

    def __init__(self, id, x):

        self._feedback = InitaRobotFeedback()
        self._result = InitaRobotResult()
        self._action_name = 'r'+str(id)+'_init_robot_ac'

        self._as = actionlib.SimpleActionServer(
            self._action_name, InitaRobotAction, self.goal_callback, False)
        self._as.start()

    def goal_callback(self, goal):

        x = goal.x
        self._result.x = x
        success = True

        if success:
            rospy.loginfo('%s: Succeeded' % self._action_name)
            self._as.set_succeeded(self._result)
