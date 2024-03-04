#! /usr/bin/env python

import rospy
from mr_motion_service.srv import InitRobot, InitRobotRequest


def connect_robots_to_central(ids):
    rate = rospy.Rate(5)

    # call services
    srv_name = "/init_robot_srv"
    rospy.wait_for_service(srv_name)
    ir_srv = rospy.ServiceProxy(srv_name, InitRobot)

    for id in ids:
        req = InitRobotRequest()
        req.id = id
        req.name = str(id)
        ir_srv(req)
        rate.sleep()
    rate.sleep()


if __name__ == "__main__":
    # ros
    rospy.init_node("call_apf_service")
    rate = rospy.Rate(5)

    # call services
    srv_name = "/init_robot_srv"
    rospy.wait_for_service(srv_name)
    ir_srv = rospy.ServiceProxy(srv_name, InitRobot)

    ids = [1, 2, 3, 4]
    for id in ids:
        req = InitRobotRequest()
        req.id = id
        req.name = str(id)
        ir_srv(req)
