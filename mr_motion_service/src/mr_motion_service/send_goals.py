#! /usr/bin/env python

# pyright: reportMissingImports=false

import rospy
import actionlib
from mr_motion_service.msg import InitaRobotAction, InitaRobotGoal


class SendGoal:
    def __init__(self, robots):
        ids = robots.ids
        self.clients = []
        self.ids = []
        for id in ids:
            goal = InitaRobotGoal()
            goal.xt = robots.xt[id-1]
            goal.yt = robots.yt[id-1]
            name = "/r"+str(id)+"/motion_action"
            client = actionlib.SimpleActionClient(name, InitaRobotAction)
            client.wait_for_server()
            client.send_goal(goal)
            self.clients.append(client)
            self.ids.append(id)
        rospy.sleep(0.4)
    
    def send_new_goal(self, i, x, y):
        goal = InitaRobotGoal()
        goal.xt = x
        goal.yt = y
        try:
            # self.clients[i].wait_for_server()
            self.clients[i].send_goal(goal)
        except:
            print("failed in sending goal")

if __name__ == "__main__":
    rospy.init_node("send_goals")

    xy =[[10, 10], [4, 4], [4, 10], [10, 4]]

    for id in range(1,5):
        goal = InitaRobotGoal()
        goal.xt = xy[id-1][0]
        goal.yt = xy[id-1][1]
        name = "/r"+str(id)+"/motion_action"
        client = actionlib.SimpleActionClient(name, InitaRobotAction)
        client.wait_for_server()
        client.send_goal(goal)
        rospy.sleep(0.4)
