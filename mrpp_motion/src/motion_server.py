#!/usr/bin/env python3

import rospy
import actionlib
import numpy as np
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from my_move.spp_pointop_topic import WayPointsTrack
from my_spp_1.msg import pp_singleAction, pp_singleResult, pp_singleFeedback


class MotionAction(object):

    def __init__(self, action_params):

        # parameters
        self.action_params = action_params
        self.name_space = action_params.name_space
        self._action_name = action_params.action_name
        
        # shutdown hook
        rospy.on_shutdown(self.shutdown)

        # start action server
        self._as = actionlib.SimpleActionServer(self._action_name, pp_singleAction,
                                                execute_cb=self.execute_cb, auto_start=False)
        self._as.start()

        rospy.loginfo(self.name_s + ' Server On')

    def shutdown(self):
        print('shutting down, from MoveAction')
        rospy.sleep(1)

    def execute_cb(self, goal):
        success = False

        # get goal data
        poses = goal.poses
        robot_path_lens = goal.robot_path_lens

        # track client's path by  WayPointsTrack of my_pointop
        # try:
        self.wpt = WayPointsTrack(poses, self.action_params)
        success = True
        # except Exception as e:
        #     print(e)

        # check action service results
        if success:
            self._result = pp_singleResult()
            self._result.result = self.name_s + " Action finished successfully"
            rospy.loginfo(self.name_s + ' server, %s: Succeeded' %
                          self._action_name)
            self._as.set_succeeded(self._result)
        else:
            rospy.loginfo(self.name_s + ' server, %s: Failed' %
                          self._action_name)


if __name__ == '__main__':
    pass