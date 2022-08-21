#! /usr/bin/env python3

import rospy
from mr_motion_service.srv import InitRobot, InitRobotResponse
from robot_action_server import InitRobotAcion


class Robot(object):
    def __init__(self, map, xs, ys, xt, yt, heading, id, nodes_count):

        self.xs = xs
        self.ys = ys
        self.xt = xt
        self.yt = yt
        self.heading = np.deg2rad(heading)
        self.start_node = (self.ys - map.y_min)*(map.nx) + \
            self.xs+abs(map.x_min)
        self.goal_node = (self.yt - map.y_min)*(map.nx) + \
            self.xt+abs(map.x_min)

        self.km = 0
        self.id = id+1
        self.csp_flag = True
        self.s_goal = self.goal_node
        self.s_last = self.start_node
        self.path = [self.start_node]       # traversed path 
        self.pred_path = [self.start_node]  # planned path
        self.G = np.inf*np.ones(nodes_count)
        self.RHS = np.inf*np.ones(nodes_count)
        self.RHS[self.goal_node] = 0
        self.start = {'node': self.start_node, 'key': np.inf*np.ones(2)}
        self.times = [0]
        self.actions = ['wait']
        self.dirs = [self.heading]
        self.res_path = [self.start_node]  # reserved path for traverse

class InitRobotService(object):
    def __init__(self):
        self.service = rospy.Service(
            "init_robot_srv", InitRobot, self.service_callback)

    def service_callback(self, req):
        self.id = req.id
        self.x = req.x
        self.y = req.y
        self.theta = req.theta
        
        InitRobotAcion(self.id, self.x)
        
        resp = InitRobotResponse()
        resp.success = True
        return resp


if __name__ == '__main__':
    rospy.init_node('init_robot_serive_server')
    Init_robot()
    rospy.spin()
