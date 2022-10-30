#! /usr/bin/env python

import rospy
from mr_motion_service.srv import InitRobot, InitRobotRequest

# ros
rospy.init_node("call_apf_service")
rate = rospy.Rate(20)

# call services
srv_name = "/init_robot_srv"
rospy.wait_for_service(srv_name)
initial_robots = rospy.ServiceProxy(srv_name, InitRobot)

ids = [1,2,3,4]

for id in ids:
    req = InitRobotRequest()
    req.id = id
    req.name = str(id)
    initial_robots(req)
