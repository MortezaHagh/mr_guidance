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
from .path_segmentation import ArcSegment, LineSegment, PureRotationSegment, WaitSegment, segment_path, Waypoint
from .path_lookahead import lookahead


class WayPointsTrack():

    def __init__(self, goal, init_params):

        # parameters
        self.step_time = 1.5
        self.path = goal.poses
        self.actions = goal.actions
        self.max_linear_speed = 0.1
        self.max_angular_speed = 0.4
        self.turning_radius = 0.1
        self.lookahead_radius = 0.5
        self.topic_type = Odometry
        self.dis_tresh = init_params.dis_tresh
        self.ang_tresh = 0.1
        self.action_name = init_params.action_name
        self.linear_max_speed = init_params.linear_max_speed
        self.angular_max_speed = init_params.angular_max_speed
        self.ns = init_params.name_space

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
        i = 1
        t_ref = rospy.get_time()
        t_step = 5
        t_thresh = 1
        for p in self.path:
            P.append(Waypoint(p.x, p.y, t_ref + i * t_step))
            i += 1
        segmented_path = segment_path(P, self.turning_radius)

        segments_with_high_error_count = 0

        for segment in segmented_path:
            self.follow_segment(segment)  # blocks until segment is traversed
            time_error = segment.t1 - rospy.get_time()
            if abs(time_error) > t_thresh:
                rospy.logwarn(f"[ns: {init_params.name_space}] Failed to finish segment {segment} at the desired time (error = {time_error})")
                segments_with_high_error_count += 1
            else:
                rospy.logdebug(f"[ns: {init_params.name_space}] Finished segment: {segment}")

        rospy.logdebug("Goad succeeded.")
        if segments_with_high_error_count > 0:
            rospy.logwarn(f"{segments_with_high_error_count} segments out of {len(segmented_path)} did not finish within their finish time window.")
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
                now = rospy.get_time()
                if segment.t1 < now + abs(error) / self.max_angular_speed:
                    # Rotate at maximum rate
                    error_sign = abs(error) / error
                    move_cmd.angular.z = -self.max_angular_speed * error_sign
                else:
                    desired_angular_speed = -error / (segment.t1 - rospy.get_time())
                    move_cmd.angular.z = desired_angular_speed
                self.cmd_vel.publish(move_cmd)
                self.rate.sleep()
            return
        elif type(segment) is WaitSegment:
            while rospy.get_time() < segment.t1:
                self.cmd_vel.publish(Twist())  # Stop the robot
                self.rate.sleep()
            return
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
                        rospy.logerr_throttle(1, f"[ns: {self.ns}] Failed to find a lookahead point for segment {segment}.")
                        continue
                else:
                    lookahead_point = xf, yf  # Use endpoint as lookahead carrot
                lookahead_point_angle = atan2(
                    lookahead_point[1] - self.position.y,
                    lookahead_point[0] - self.position.x,
                )
                # Calculate linear rate (approximates a straight path to xf, yf)
                move_cmd = Twist()
                now = rospy.get_time()
                dist_to_end_of_segment = hypot(self.position.x - xf, self.position.y - yf)
                if segment.t1 < now + dist_to_end_of_segment / self.max_linear_speed:
                    move_cmd.linear.x = self.max_linear_speed
                else:
                    move_cmd.linear.x = dist_to_end_of_segment / (segment.t1 - now)
                # Calculate angular rate
                angular_error = self.orientation - lookahead_point_angle
                if angular_error > pi:
                    angular_error -= 2 * pi
                elif angular_error < -pi:
                    angular_error += 2 * pi
                # The following coefficient keeps the turning radius equal to self.turning_radius
                # Proof: let omega = kp * theta & omega = v/R. Also note that for two intersecting circles, theta = atan(r/R).
                # Relevant: https://www.ri.cmu.edu/pub_files/pub3/coulter_r_craig_1992_1/coulter_r_craig_1992_1.pdf
                Kp = move_cmd.linear.x * atan(self.lookahead_radius / self.turning_radius) / self.turning_radius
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
