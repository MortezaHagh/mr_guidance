#! /usr/bin/bash python

# pyright: reportMissingImports=false

import tf
import rospy
import actionlib
import numpy as np
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from math import sqrt, pow, pi, atan2
from tf.transformations import euler_from_quaternion
from mr_motion_service.msg import WPTrackAction, WPTrackResult, WPTrackFeedback
from mr_motion_service.msg import ppath
from geometry_msgs.msg import Point

class WayPointsTrack():

    def __init__(self, init_params):

        self.ri = 0
        self.ids = []
        self.newPath = []

        # preallocation
        self.x = []
        self.y = []
        self.z = 0
        
        # flags
        self.last = False
        self.failure = False       # failure in motion planning
        self.plan_flag = True      # triggers planning for remaining path

        # parameters
        self.goal_node = 0
        self.path = []
        self.linear_speed = 1.0  # 1.0
        self.angular_speed = 1.5  # 1.0
        self.topic_type = Odometry
        self.path_unit = init_params.path_unit
        self.dis_tresh = init_params.dis_tresh
        self.ang_tresh0 = init_params.ang_tresh0
        self.ang_tresh1 = init_params.ang_tresh1
        # self.ang_tresh2 = init_params.ang_tresh2
        self.name_space = init_params.name_space
        self.linear_min_speed = 0
        self.linear_max_speed = init_params.linear_max_speed
        self.angular_max_speed = init_params.angular_max_speed

        self.action_name = self.name_space+'/wp_track'

        # rate
        self.rate = rospy.Rate(10)

        # shutdown hook
        # rospy.on_shutdown(self.shutdown)

        # /cmd_vel puplisher
        self.cmd_vel = rospy.Publisher(init_params.cmd_topic, Twist, queue_size=5)
        self.pxyz = rospy.Publisher(self.name_space+"/xyz", Point, queue_size=5)

        # listener
        self.topic = init_params.lis_topic
        self.check_topic()
        rospy.Subscriber(self.topic, self.topic_type, self.get_odom)
        rospy.wait_for_message(self.topic, self.topic_type, timeout=3.0)
        rospy.Subscriber(self.name_space+"/data", ppath, self.callback)


        # action
        self._result = WPTrackResult()
        self._feedback = WPTrackFeedback()
        self._as = actionlib.SimpleActionServer(self.action_name, WPTrackAction, self.goal_callback, False)
        self._as.start()
        print(self.name_space + ": Action Server " + self.action_name + " is running. ")

    def set_start(self, pstart, counter):
        self.path = [pstart]
        self.ids = []
        #-------------------------  goal_callback  ---------------------------------------------------#

    def goal_callback(self, goal):
        self.x = []
        self.y = []
        self.z = 0
        self.newPath = []
        # flags
        self.last = False
        self.failure = False       # failure in motion planning
        self.plan_flag = True      # triggers planning for remaining path
        
        # rospy.wait_for_message(self.name_space+"/data", ppath)
        j = 1
        i = 0
        self.ri = 0
        motion_flag = True
        goal_node = goal.goal
        while motion_flag:

            if i < len(self.path)-1:
                j=1
                next=-1

                # self._feedback.node = self.path[i].node
                # self._feedback.plan_flag = False
                # self._as.publish_feedback(self._feedback)

                if goal_node==self.path[i+1].node:
                    j=2
                    motion_flag = False

                if i<len(self.path)-2:
                    j=3
                    dtheta = abs(self.path[i].theta-self.path[i+2].theta)
                    if dtheta<0.2:
                        next = 1
                    else:
                        self.z = self.z + round(dtheta, 5)
                
                # move
                move_res = self.move_2(self.path[i], self.path[i+1], next)
                # if move_res==-1:
                #     self._as.set_aborted()
                #     return

                self._feedback.node = self.path[i].node
                self._feedback.plan_flag = False
                self._as.publish_feedback(self._feedback)
                
                if i == len(self.path)-3 and motion_flag:
                    j=4
                    self.plan_flag = True
                else:
                    j=5
                    self.plan_flag = False

                self._feedback.node = -1
                self._feedback.plan_flag = self.plan_flag
                self._as.publish_feedback(self._feedback)
                i += 1
                self.ri +=1
            else:
                j=6
                self.stop()
                if self.newPath!=[]:
                        l1 = self.newPath[-1]
                        l2 = self.path[-1]
                        if l1.node==l2.node:
                            pass
                        else:
                            self.path.extend(self.newPath)
            print(self.name_space+"///////", j)
            self.rate.sleep()
            

        self.stop()
        self.path=[]

        # result
        success = True
        if success:
            self._result.result = True
            rospy.loginfo('%s: WPT Succeeded' % self.action_name)
            self._as.set_succeeded(self._result)

    #------------------------------- add_path --------------------------------------#

    def add_path(self, new_path):
        # path_nodes = [n.node for n in self.path]
        # new_path_nodes = [n.node for n in new_path]
        
        # if len(path_nodes)>self.ri+2:
        #     flag = False
        #     sn = 0
        #     for n in new_path_nodes[-1::-1]:
        #         for p in path_nodes[self.ri+1:]:
        #             if n==p:
        #                 flag = True
        #                 si = new_path_nodes.index(n)
        #                 sp = path_nodes.index(n)
        #                 break
            
        #     if flag:
        #         temp = self.path[sp+1:]
        #         self.path = self.path[:sp+1]
        #         new_path = new_path[si+1:]

        #         for n in temp:
        #             self._feedback.node = n.node
        #             self._feedback.plan_flag = False
        #             self._as.publish_feedback(self._feedback)
        
        self.path.extend(new_path)

    #-------------------------------  move_2  ------------------------------------#

    def move_2(self, current, goal, next):
        
        dis_tresh = self.dis_tresh
        if next!=-1:
            dis_tresh = dis_tresh*4
        
        r = 3*self.dis_tresh  # 2
        ahead = self.dis_tresh/2  # 1

        goal_x0, goal_y0 = goal.x, goal.y
        goal_x, goal_y = goal_x0, goal_y0
        dx = round(goal.x - current.x,1)
        dy = round(goal.y - current.y, 1)
        if dy == 0:
            goal_x = goal_x0+ahead*np.sign(dx)
        else:
            goal_y = goal_y0+ahead*np.sign(dy)

        # get odom data and calculate distance
        move_cmd = Twist()
        position = self.position
        orientation = self.orientation
        distance = sqrt(pow(goal_x - position.x, 2) +
                        pow(goal_y - position.y, 2))

        while distance > dis_tresh:
            
            # save data
            tempx = round(position.x/self.path_unit, 3)
            tempy = round(position.y/self.path_unit, 3)
            self.x.append(tempx)
            self.y.append(tempy)
            tempP = Point()
            tempP.x = tempx
            tempP.y = tempy
            tempP.z = self.z
            self.publish_once(tempP)

            # get odom data
            position = self.position
            orientation = self.orientation
            current_x = position.x
            current_y = position.y
            distance = sqrt(pow((goal_x - current_x), 2) +
                            pow((goal_y - current_y), 2))
            if distance <= dis_tresh:
                break

            #triangle
            if dy == 0:
                delxy = goal_y - current_y
                tempxy = goal_x - current_x
                sxy = np.sign(tempxy)
                theta = np.pi/2
            else:
                delxy = current_x - goal_x
                tempxy = goal_y - current_y
                sxy = np.sign(tempxy)
                theta = np.pi
            path_angle = theta - sxy*np.arccos(delxy/r)

            if np.isnan(path_angle):
                print(self.name_space, "%%%%%%%%%%%%%%%%%%%%", self.ri)
                # return -1

            # angular velocity
            angle_diff = path_angle-orientation
            angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))

            angular_speed = self.angular_speed * angle_diff
            if angular_speed >= 0:
                move_cmd.angular.z = min(angular_speed, self.angular_max_speed)
            else:
                move_cmd.angular.z = max(angular_speed, -self.angular_max_speed)

            # linear velocity
            x_speed = self.linear_speed * (distance-self.dis_tresh*0) * min(1, (self.ang_tresh1/abs(angle_diff))**2)  # **1
            move_cmd.linear.x = min(x_speed, self.linear_max_speed)
            # move_cmd.linear.x = max(x_speed, self.linear_min_speed)

            # publish cmd
            self.cmd_vel.publish(move_cmd)
            self.rate.sleep()
        return 0
        # self.stop()
            
    def heading(self, theta, ang_tresh):
        move_cmd = Twist()
        orientation = self.orientation
        theta = theta + np.sign(theta)*ang_tresh/2
        angle_diff = theta - orientation
        angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))

        while abs(angle_diff) > ang_tresh:
            orientation = self.orientation
            angle_diff = theta - orientation
            angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))

            angular_speed = self.angular_speed * angle_diff

            if angular_speed >= 0:
                move_cmd.angular.z = min(angular_speed, self.angular_max_speed)
            else:
                move_cmd.angular.z = max(
                    angular_speed, -self.angular_max_speed)

            move_cmd.linear.x = 0.0
            self.cmd_vel.publish(move_cmd)
            self.rate.sleep()

        self.stop()

    def move_1(self, current, goal):

        # extend goal further
        ahead = self.dis_tresh
        goal_x0, goal_y0 = goal.x, goal.y
        goal_x, goal_y = goal_x0, goal_y0
        dx, dy = goal.x - current.x, goal.y-current.y
        if dy == 0:
            goal_x = goal_x0+ahead*np.sign(dx)
        else:
            goal_y = goal_y0+ahead*np.sign(dy)

        # get odom data and calculate distance
        move_cmd = Twist()
        position = self.position
        orientation = self.orientation
        distance = sqrt(pow(goal_x - position.x, 2) +
                        pow(goal_y - position.y, 2))

        while distance > self.dis_tresh:

            # get odom data
            position = self.position
            orientation = self.orientation

            # distance
            distance = sqrt(pow((goal_x - position.x), 2) +
                            pow((goal_y - position.y), 2))

            if distance <= self.dis_tresh:
                break

            # linear velocity
            x_speed = self.linear_speed * (distance)
            move_cmd.linear.x = min(
                x_speed, self.linear_max_speed)

            # angular velocity
            path_angle = atan2(goal_y - position.y, goal_x - position.x)
            angle_diff = path_angle-orientation
            angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))
            angular_speed = self.angular_speed * angle_diff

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


    def stop(self):
        t = 0
        while t < 10:
            self.cmd_vel.publish(Twist())
            self.rate.sleep()
            t += 1

    #----------------------check_topic--get_odom--shutdown--------------------------------------#

    def check_topic(self):
        topic_msg = None
        rospy.loginfo(self.action_name + " WayPointsTrack, checking topic ...")
        while topic_msg is None:
            try:
                topic_msg = rospy.wait_for_message(self.topic, self.topic_type, timeout=3.0)
                rospy.logdebug(self.action_name + " WayPointsTrack, current topic is ready!")
            except:
                rospy.loginfo(self.action_name + " WayPointsTrack, current topic is not ready yet, retrying ...")
        topic_msg = None

    def get_odom(self, odom):
        self.position = odom.pose.pose.position
        quaternion = odom.pose.pose.orientation
        orientation = euler_from_quaternion([quaternion.x, quaternion.y, quaternion.z, quaternion.w])
        self.orientation = orientation[2]

    def shutdown(self):
        print(self.name_space + ": " + self.action_name + " WayPointsTrack, shutting down.")
        self.stop()


    def callback(self, msg):
        new_path = msg.path
        self.newPath = new_path
        # if msg.id in self.ids:
        #     pass
        # else:
        print(self.name_space, "got msg======")
        print(self.path[-1])
        print(self.name_space, "----")
        self.add_path(new_path)
        self.ids.append(msg.id)
        print(new_path)
        print(self.name_space, "-------------------------------------------")
        

    def publish_once(self, data): 

        while True: 
            connections = self.pxyz.get_num_connections() 
            if connections > 0: 
                self.pxyz.publish(data) 
                break 
            else: 
                self.rate.sleep() 