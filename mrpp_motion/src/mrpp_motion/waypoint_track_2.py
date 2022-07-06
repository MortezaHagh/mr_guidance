#! /usr/bin/bash python3

import tf
import rospy
import time
import numpy as np
from nav_msgs.msg import Odometry
from math import sqrt, pow, pi, atan2
from geometry_msgs.msg import Twist
from tf.transformations import euler_from_quaternion


class WayPointsTrack():

    def __init__(self, goal, init_params):

        # parameters
        self.step_time = 5
        self.path = goal.poses
        self.actions = goal.actions
        self.linear_speed = 1.0  # 1.0
        self.angular_speed = 1.0  # 0.5
        self.topic_type = Odometry
        self.name_space = init_params.name_space
        self.dis_tresh = init_params.dis_tresh
        self.ang_tresh0 = init_params.ang_tresh0
        self.ang_tresh1 = init_params.ang_tresh1
        self.ang_tresh2 = init_params.ang_tresh2
        self.action_name = init_params.action_name
        self.linear_max_speed = init_params.linear_max_speed
        self.angular_max_speed = init_params.angular_max_speed
        self.linear_min_speed = init_params.linear_min_speed
        self.angular_min_speed = init_params.angular_min_speed

        # rate & shutdown hook
        self.rate = rospy.Rate(10)
        rospy.on_shutdown(self.shutdown)

        # /cmd_vel puplisher
        self.cmd_vel = rospy.Publisher(
            init_params.cmd_topic, Twist, queue_size=5)

        # listener
        self.topic = init_params.lis_topic
        self.check_topic_ready()
        rospy.Subscriber(self.topic, self.topic_type, self.get_odom)

        # move one by one to waypoints in the list
        waypoints = self.path
        rospy.wait_for_message(self.topic, self.topic_type, timeout=3.0)
        for i in range(1, len(waypoints)):
            if self.actions[i] == 'wait':
                print(self.name_space+"wait")
                rospy.sleep(self.step_time)

            elif self.actions[i] == 'move':
                t1 = rospy.Time.now().to_sec()
                self.move(waypoints[i-1], waypoints[i]) # move move2
                t2 = rospy.Time.now().to_sec()-t1
                print(self.name_space+" move ==== ", t2)
                if t2 < self.step_time:
                    rospy.sleep(self.step_time-t2)

            elif self.actions[i] == 'turn':
                t1 = rospy.Time.now().to_sec()
                self.heading(waypoints[i].theta, self.ang_tresh2)
                t2 = rospy.Time.now().to_sec()-t1
                print(self.name_space+" turn ====== ", t2)
                if t2 < self.step_time:
                    rospy.sleep(self.step_time-t2)

            # t1 = time.process_time()
            # t2 = time.process_time()-t1

            rospy.loginfo("hey")

    def check_topic_ready(self):
        self.topic_msg = None
        rospy.loginfo(self.action_name + " WayPointsTrack, checking topic ...")
        while self.topic_msg is None:
            try:
                self.topic_msg = rospy.wait_for_message(
                    self.topic, self.topic_type, timeout=3.0)
                rospy.logdebug(self.action_name +
                               " WayPointsTrack, current topic is ready => " + str(self.topic_msg))
            except:
                rospy.loginfo(self.action_name +
                              " WayPointsTrack, current topic is not ready yet, retrying for getting topic")
        return self.topic_msg

    def get_odom(self, odom):
        quaternion = odom.pose.pose.orientation
        orientation = euler_from_quaternion(
            [quaternion.x, quaternion.y, quaternion.z, quaternion.w])
        self.orientation = orientation[2]
        # print(np.rad2deg(self.orientation))
        self.position = odom.pose.pose.position

    def shutdown(self):
        print(self.action_name+" WayPointsTrack, shutting down.")
        self.cmd_vel.publish(Twist())

    def move(self, current, goal):
        ahead = self.dis_tresh
        goal_x, goal_y = goal.x, goal.y
        dx, dy = current.x-goal.x, current.y-goal.y
        if dy == 0:
            goal_x = goal_x+ahead
        else:
            goal_y = goal_y+ahead

        # get odom data, goal & distance
        move_cmd = Twist()
        position = self.position
        orientation = self.orientation
        distance = sqrt(pow(goal_x - position.x, 2) +
                        pow(goal_y - position.y, 2))

        while distance > self.dis_tresh:

            # get odom data
            position = self.position
            orientation = self.orientation
            start_x = position.x
            start_y = position.y

            # distance
            distance = sqrt(pow((goal_x - start_x), 2) +
                            pow((goal_y - start_y), 2))
            if distance <= self.dis_tresh:
                break

            # linear velocity
            x_speed = self.linear_speed * distance
            move_cmd.linear.x = min(
                x_speed, self.linear_max_speed)

            # angular velocity
            angular_speed = 0
            path_angle = atan2(goal_y - start_y, goal_x - start_x)
            angle_diff = path_angle-orientation
            angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))
            angular_speed = self.angular_speed * angle_diff * abs((distance-self.dis_tresh)/distance) ###

            if angular_speed >= 0:
                move_cmd.angular.z = min(angular_speed, self.angular_max_speed)
            else:
                move_cmd.angular.z = max(
                    angular_speed, -self.angular_max_speed)

            if abs(angle_diff) > self.ang_tresh1:
                move_cmd.linear.x = 0.0
                self.cmd_vel.publish(move_cmd)
                self.rate.sleep()
                continue

            # publish cmd
            self.cmd_vel.publish(move_cmd)
            self.rate.sleep()

        self.stop()

    def heading(self, theta, ang_tresh):
        orientation = self.orientation
        move_cmd = Twist()
        angle_diff = theta - orientation
        angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))

        while abs(angle_diff) > ang_tresh:
            orientation = self.orientation
            angle_diff = theta - orientation
            angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))

            angular_speed = self.angular_speed * angle_diff

            if angular_speed >= 0:
                # angular_speed = max(angular_speed, self.angular_min_speed)
                move_cmd.angular.z = min(angular_speed, self.angular_max_speed)
            else:
                # angular_speed = min(angular_speed, -self.angular_min_speed)
                move_cmd.angular.z = max(
                    angular_speed, -self.angular_max_speed)

            move_cmd.linear.x = 0.0
            self.cmd_vel.publish(move_cmd)
            self.rate.sleep()

        self.stop()

    def move2(self, current, goal):
        step = 0.2
        ahead = self.dis_tresh
        dx, dy = current.x-goal.x, current.y-goal.y
        if dy == 0:
            print("dy ", dx, dy)
            x = np.arange(current.x, goal.x, step)
            x = np.append(x, goal.x+ahead)
            y = goal.y*np.ones(len(x))
            print(x, y)
        else:
            print("dy ", dx, dy)
            y = np.arange(current.y, goal.y, step)
            y = np.append(y, goal.y+ahead)
            x = goal.x*np.ones(len(y))
            print(x, y)

        # get odom data, goal & distance
        move_cmd = Twist()
        position = self.position
        orientation = self.orientation
        distance = sqrt(pow(x[-1] - position.x, 2) +
                        pow(y[-1] - position.y, 2))

        while distance > self.dis_tresh:

            # get odom data
            position = self.position
            orientation = self.orientation
            current_x = position.x
            current_y = position.y
            distance = sqrt(pow((x[-1] - current_x), 2) +
                            pow((y[-1] - current_y), 2))
            if distance <= self.dis_tresh:
                break

            # linear velocity
            x_speed = self.linear_speed * distance
            move_cmd.linear.x = min(
                x_speed, self.linear_max_speed)

            i = 1
            disxy = sqrt(pow(x[i] - position.x, 2) +
                         pow(y[i] - position.y, 2))
            while disxy > self.dis_tresh:
                # get odom data
                position = self.position
                orientation = self.orientation
                current_x = position.x
                current_y = position.y
                disxy = sqrt(pow(x[i] - position.x, 2) +
                             pow(y[i] - position.y, 2))
                if disxy <= self.dis_tresh:
                    break

                # angular velocity
                angular_speed = 0
                path_angle = atan2(y[i] - current_y, x[i] - current_x)
                angle_diff = path_angle-orientation
                angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))
                angular_speed = self.angular_speed * angle_diff

                if angular_speed >= 0:
                    move_cmd.angular.z = min(
                        angular_speed, self.angular_max_speed)
                else:
                    move_cmd.angular.z = max(
                        angular_speed, -self.angular_max_speed)

                if abs(angle_diff) > self.ang_tresh1:
                    move_cmd.linear.x = 0.0
                    self.cmd_vel.publish(move_cmd)
                    self.rate.sleep()
                    continue

                # publish cmd
                self.cmd_vel.publish(move_cmd)
                self.rate.sleep()

            i += 1

        self.stop()

    def stop(self):
        t = 0
        while t < 10:
            self.cmd_vel.publish(Twist())
            self.rate.sleep()
            t += 1
