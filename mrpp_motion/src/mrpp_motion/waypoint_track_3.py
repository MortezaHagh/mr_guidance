#! /usr/bin/bash python3

import tf
import rospy
import time
from math import hypot, atan, atan2, sin, cos
import numpy as np
from nav_msgs.msg import Odometry, Path
from math import sqrt, pow, pi, atan2
from geometry_msgs.msg import Twist, PoseStamped
from tf.transformations import euler_from_quaternion
from mrpp_motion.path_segmentation import ArcSegment, LineSegment, PureRotationSegment, WaitSegment, segment_path, Waypoint
from mrpp_motion.path_lookahead import lookahead


class WayPointsTrack():

    def __init__(self, goal, init_params):

        # parameters
        self.step_time = 1.5
        self.path = goal.poses
        self.actions = goal.actions
        self.linear_speed = 0.1
        self.angular_speed = 0.2
        self.turning_radius = 0.1
        self.lookahead_radius = 0.5
        self.topic_type = Odometry
        self.dis_tresh = init_params.dis_tresh
        self.ang_tresh = 0.1
        self.action_name = init_params.action_name
        self.linear_max_speed = init_params.linear_max_speed
        self.angular_max_speed = init_params.angular_max_speed

        # rate & shutdown hook
        self.rate = rospy.Rate(10)
        rospy.on_shutdown(self.shutdown)

        # /cmd_vel puplisher
        self.cmd_vel = rospy.Publisher(
            init_params.cmd_topic, Twist, queue_size=5)

        # /ti/path publisher (for diagnostics)
        self.path_publisher = rospy.Publisher(f'{init_params.name_space}/path', Path, queue_size=10)

        # listener
        self.topic = init_params.lis_topic
        self.check_topic_ready()
        rospy.Subscriber(self.topic, self.topic_type, self.get_odom)

        # follow path
        P = []
        i = 0
        for p in self.path:
            if len(P) > 0 and P[-1].x == p.x and P[-1].y == p.y:
                continue  # skip waits for now
            P.append(Waypoint(p.x, p.y, i))
            i += 1
        segmented_path = segment_path(P, self.turning_radius)

        for segment in segmented_path:
            rospy.logdebug(f"[ns: {init_params.name_space}] Following segment: {segment}")
            self.follow_segment(segment)  # blocks until segment is traversed

        rospy.logdebug("Goad succeeded.")
        self.cmd_vel.publish(Twist())  # Stop


    def follow_segment(self, segment):
        if type(segment) is LineSegment:
            xf = segment.x1
            yf = segment.y1
        elif type(segment) is ArcSegment:
            xf = segment.cx + segment.r * cos(segment.a1)
            yf = segment.cy + segment.r * sin(segment.a1)
        elif type(segment) is PureRotationSegment:
            # Rotate in place
            while abs(self.orientation - segment.a1) > self.ang_tresh:
                move_cmd = Twist()
                error = self.orientation - segment.a1
                error_sign = abs(error) / error
                move_cmd.angular.z = -self.angular_speed * error_sign
                self.cmd_vel.publish(move_cmd)
                self.rate.sleep()
            return
        elif type(segment) is WaitSegment:
            return  # TODO: implement
        else:
            raise NotImplemented()

        while True:
            rospy.wait_for_message(self.topic, self.topic_type, timeout=3.0)

            # Publish path for debugging purposes
            msg = Path()
            msg.header.frame_id = 'map'
            for pose in self.path:
                pose_ = PoseStamped()
                pose_.pose.position.x = pose.x
                pose_.pose.position.y = pose.y
                msg.poses.append(pose_)
            self.path_publisher.publish(msg)

            # Check if segment is finished
            dist_to_goal = hypot(self.position.x - xf, self.position.y - yf)
            if dist_to_goal < self.dis_tresh:
                break

            # Use pure pursuit for geometric segments
            if type(segment) is ArcSegment or type(segment) is LineSegment:
                if dist_to_goal > self.lookahead_radius:
                    lookahead_point = lookahead(
                        [segment],
                        self.position.x,
                        self.position.y,
                        self.orientation,
                        self.lookahead_radius
                    )  # Use the intersection of the segment with lookahead circle as lookahead carrot
                    if lookahead_point is None:
                        rospy.logerr_throttle(1, f"Failed to find a lookahead point for segment {segment}.")
                        continue
                else:
                    lookahead_point = xf, yf  # Use endpoint as lookahead carrot
                lookahead_point_angle = atan2(
                    lookahead_point[1] - self.position.y,
                    lookahead_point[0] - self.position.x,
                )
                move_cmd = Twist()
                move_cmd.linear.x = self.linear_speed
                angular_error = self.orientation - lookahead_point_angle
                if angular_error > pi:
                    angular_error -= 2 * pi
                elif angular_error < -pi:
                    angular_error += 2 * pi
                # The following coefficient keeps the turning radius equal to self.turning_radius
                # Proof: let omega = kp * theta & omega = v/R. Also note that for two intersecting circles, theta = atan(r/R).
                # Relevant: https://www.ri.cmu.edu/pub_files/pub3/coulter_r_craig_1992_1/coulter_r_craig_1992_1.pdf
                Kp = self.linear_speed * atan(self.lookahead_radius / self.turning_radius) / self.turning_radius
                move_cmd.angular.z = np.clip(-Kp * angular_error, -self.angular_max_speed, self.angular_max_speed)
                self.cmd_vel.publish(move_cmd)
            self.rate.sleep()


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

    def go_to_point(self, goal):
        rospy.wait_for_message(self.topic, self.topic_type, timeout=3.0)
        move_cmd = Twist()

        # get odom data, goal & distance
        position = self.position
        orientation = self.orientation
        goal_x, goal_y = goal.x, goal.y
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
            angular_speed = 0
            path_angle = atan2(goal_y - start_y, goal_x - start_x)
            angle_diff = path_angle-orientation
            angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))

            if abs(angle_diff) > self.ang_tresh0:
                angular_speed = self.angular_speed * angle_diff

            if move_cmd.angular.z > 0:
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

            if move_cmd.angular.z > 0:
                move_cmd.angular.z = min(angular_speed, self.angular_max_speed)
            else:
                move_cmd.angular.z = max(
                    angular_speed, -self.angular_max_speed)

            move_cmd.linear.x = 0.0
            self.cmd_vel.publish(move_cmd)
            self.rate.sleep()

        self.stop()

    def stop(self):
        self.cmd_vel.publish(Twist())
        rospy.sleep(0.2)
