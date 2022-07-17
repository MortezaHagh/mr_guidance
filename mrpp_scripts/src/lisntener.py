#! /usr/bin/env python3

import rospy
import matplotlib.pyplot as plt
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


class Listeners(object):
    def __init__(self):
        self.t = 0
        self.vx = 0
        self.vy = 0
        self.vz = 0
        self.lt = []
        self.lvx = []
        self.lvy = []
        self.lvz = []
        self.lcmd_vx = []
        self.lcmd_vz = []
        self.rate = rospy.Rate(10)
        rospy.on_shutdown(self.shutdown_hook)
        rospy.Subscriber("/cmd_vel", Twist, self.cmd_callback)
        rospy.Subscriber("/odom", Odometry, self.odom_callback)

        while not rospy.is_shutdown():
            self.lt.append(self.t)
            self.lvx.append(self.vx)
            self.lvy.append(self.vy)
            self.lvz.append(self.vz)
            self.rate.sleep()

    def cmd_callback(self, msg):
        self.cmd_vx = msg.linear.x
        self.cmd_vz = msg.angular.z
        # print(self.cmd_vx, " --- ", self.cmd_vz)

    def odom_callback(self, msg):
        self.t = round(msg.header.stamp.nsecs+msg.header.stamp.nsecs//1000000, 4)
        self.vx = round(msg.twist.twist.linear.x, 3)
        self.vy = round(msg.twist.twist.linear.y, 3)
        self.vz = round(msg.twist.twist.angular.z, 3)
        # print(self.vx, " --- ", self.vy, " --- ", self.vz)

    def shutdown_hook(self):
        plt.plot(self.lt, self.lvx)
        plt.show()
        print("\n bye!")


# ros node
rospy.init_node("MRPP", anonymous=True)
l = Listeners()
# rospy.spin()
