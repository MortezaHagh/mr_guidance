#! /usr/bin/bash python3

import tf
import rospy
import numpy as np
from nav_msgs.msg import Odometry
from math import sqrt, pow, pi, atan2
from geometry_msgs.msg import Twist
from tf.transformations import euler_from_quaternion


class WayPointsTrack():

    def __init__(self, path, init_params):

        # parameters
        self.path = path
        self.linear_speed = 1.5
        self.angular_speed = 0.5
        self.dis_tresh = init_params.dis_tresh
        self.ang_tresh = init_params.ang_tresh
        self.action_name = init_params.action_name
        self.linear_max_speed = init_params.linear_max_speed
        self.angular_max_speed = init_params.angular_max_speed

        # rate & shutdown hook
        self.rate = rospy.Rate(40)
        rospy.on_shutdown(self.shutdown)

        # /cmd_vel puplisher
        self.cmd_vel = rospy.Publisher(
            init_params.cmd_topic, Twist, queue_size=5)

        # listener
        self.topic = init_params.lis_topic
        temp_topic = self.topic.split('/')[-1]
        if temp_topic == 'odom':
            self.topic_type = Odometry
            self.feedback = self.get_odom
        elif temp_topic == 'robot_abs_position':
            self.topic_type = Twist
            self.feedback = self.get_pose
        else:
            raise Exception(
                self.action_name + " topic name you entered (%s) is not valid." % self.topic)

        self.check_topic_ready()
        rospy.Subscriber(self.topic, self.topic_type, self.feedback)

        # move one by one to waypoints in the list
        waypoints = self.path
        for i in range(1, len(waypoints)):
            self.go_to_point(waypoints[i])
            self.heading(waypoints[i])
            rospy.loginfo(self.action_name +
                          " WayPointsTrack, reached goal %d" % (i+1))

    def check_topic_ready(self):
        self.topic_msg = None
        rospy.loginfo(self.action_name + " WayPointsTrack, Checking Topic...")
        while self.topic_msg is None:
            try:
                self.topic_msg = rospy.wait_for_message(
                    self.topic, self.topic_type, timeout=3.0)
                rospy.logdebug(self.action_name +
                               "WayPointsTrack, Current Topic is READY => " + str(self.topic_msg))
            except:
                rospy.loginfo(self.action_name +
                              "WayPointsTrack, Current Topic is not ready yet, retrying for getting odom")
        rospy.loginfo(self.action_name +
                      "WayPointsTrack, Checking Topic...Done")
        return self.topic_msg

    def get_odom(self, odom):
        quaternion = odom.pose.pose.orientation
        orientation = euler_from_quaternion(
            [quaternion.x, quaternion.y, quaternion.z, quaternion.w])
        self.orientation = orientation[2]
        self.position = odom.pose.pose.position

    def get_pose(self, pose):
        self.orientation = np.deg2rad(pose.angular.z)
        temp = pose.linear
        temp.x = temp.x - 0
        temp.y = temp.y - 0
        self.position = temp

    def shutdown(self):
        print(self.action_name+"shutting down, from WayPointsTrack.")
        self.cmd_vel.publish(Twist())
        rospy.sleep(0.5)

    def go_to_point(self, goal):
        rospy.wait_for_message(self.topic, self.topic_type, timeout=3.0)
        move_cmd = Twist()

        # get odom data, goal & distance
        position = self.position
        orientation = self.orientation
        goal_z = np.deg2rad(goal.theta)
        goal_x, goal_y = goal.x, goal.y
        rospy.loginfo(self.action_name+" WayPointsTrack, goal: x:%.2f y:%.2f theta:%.2f" %
                      (goal_x, goal_y, goal.theta))
        distance = sqrt(pow(goal_x - position.x, 2) +
                        pow(goal_y - position.y, 2))

        while distance > self.dis_tresh:
            # get odom data
            position = self.position
            orientation = self.orientation
            start_x = position.x
            start_y = position.y

            # linear velocity
            distance = sqrt(pow((goal_x - start_x), 2) +
                            pow((goal_y - start_y), 2))
            move_cmd.linear.x = min(
                self.linear_speed * distance, self.linear_max_speed)

            # angular velocity
            path_angle = atan2(goal_y - start_y, goal_x - start_x)
            angle_diff = path_angle - orientation
            angle_diff = (angle_diff + pi) % (2*pi) - pi
            if angle_diff > pi:
                angle_diff = angle_diff - 2*pi
            elif angle_diff < -pi:
                angle_diff = angle_diff + 2*pi
            angular_speed = self.angular_speed * angle_diff

            if move_cmd.angular.z > 0:
                move_cmd.angular.z = min(angular_speed, self.angular_max_speed)
            else:
                move_cmd.angular.z = max(
                    angular_speed, -self.angular_max_speed)

            if abs(angle_diff) > self.ang_tresh:
                move_cmd.linear.x = 0.0
                self.cmd_vel.publish(move_cmd)
                self.rate.sleep()
                continue

            # publish cmd
            self.cmd_vel.publish(move_cmd)
            self.rate.sleep()

        self.cmd_vel.publish(Twist())
        rospy.sleep(0.2)

    def heading(self, waypoint):
        goal_z = np.deg2rad(waypoint.theta)
        orientation = self.orientation
        move_cmd = Twist()
        # adjust orientation at goal position
        angle_diff = orientation - goal_z
        angle_diff = (angle_diff + pi) % (2*pi) - pi
        if angle_diff > pi:
            angle_diff = angle_diff-2*pi
        elif angle_diff < -pi:
            angle_diff = angle_diff+2*pi

        while abs(angle_diff) > self.ang_tresh:
            orientation = self.orientation
            angle_diff = goal_z - orientation
            angle_diff = (angle_diff + pi) % (2*pi) - pi
            if angle_diff > pi:
                angle_diff = angle_diff-2*pi
            elif angle_diff < -pi:
                angle_diff = angle_diff+2*pi

            angular_speed = self.angular_speed * angle_diff

            if move_cmd.angular.z > 0:
                move_cmd.angular.z = min(angular_speed, self.angular_max_speed)
            else:
                move_cmd.angular.z = max(
                    angular_speed, -self.angular_max_speed)

            move_cmd.linear.x = 0.0
            self.cmd_vel.publish(move_cmd)
            self.rate.sleep()

        self.cmd_vel.publish(Twist())
        rospy.sleep(0.2)


if __name__ == '__main__':
    from geometry_msgs.msg import Pose2D
    rospy.init_node("pointop")

    # parameters for swimbot
    lis_topic = '/odom'
    action_name = "srpp_action"
    cmd_topic = '/cmd_vel'
    path_strategy_short = 1
    angular_max_speed = 0.2
    linear_max_speed = 0.1
    dis_tresh = 0.1
    ang_tresh = 0.05
    ns = ''

    p = Pose2D()
    p2 = Pose2D()
    p.x = 0.0
    p.y = 0
    p.theta = 90
    p2.x = 0
    p2.y = 0
    p2.theta = -180
    path = [p]

    wp = WayPointsTrack(path, linear_max_speed,
                        angular_max_speed, lis_topic, cmd_topic, dis_tresh, ang_tresh)
