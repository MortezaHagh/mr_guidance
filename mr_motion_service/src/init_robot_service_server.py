#! /usr/bin/env python3

import rospy
from robot_action_server import InitRobotAcion
from mr_motion_service.srv import InitRobot, InitRobotResponse


class Robot(object):
    def __init__(self, xs, ys, id=0, name="r", theta=0, xt=0, yt=0, goal_node=0, start_node=0):
        self.id = id
        self.xs = xs
        self.ys = ys
        self.xt = xt
        self.yt = yt
        self.name = name
        self.theta = theta
        self.goal_node = goal_node
        self.start_node = start_node
        

class InitRobotService(object):
    def __init__(self, model, gv_obj):
        self.gv = gv_obj
        self.robots = []
        self.model = model
        self.robots_id = [0]
        self.robot_count = 0
        self.service = rospy.Service(
            "init_robot_srv", InitRobot, self.service_callback)

    def service_callback(self, req):
        #
        xs = req.xs
        ys = req.ys
        xt = req.xt
        yt = req.yt
        name = req.name
        theta = req.theta
        id = self.robots_id[-1]
        robot = Robot(xs, ys, id, name, theta, xt, yt)

        # action
        ac = InitRobotAcion(self.model, self.gv, robot)

        # if successful
        self.robot_count += 1
        self.robots.append(robot)
        self.robots_id.append(self.robots_id[-1]+1)

        resp = InitRobotResponse()
        resp.success = True
        resp.id = id

        return resp


if __name__ == '__main__':
    rospy.init_node('init_robot_serive_server')
    Init_robot()
    rospy.spin()
