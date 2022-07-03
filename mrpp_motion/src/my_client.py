import rospy
import actionlib
from geometry_msgs.msg import Pose2D
from my_spp_1.msg import pp_singleAction, pp_singleGoal, pp_singleResult


class Client():

    def __init__(self, action_name, path, path_unit):
        self.path = path
        self.path_unit = path_unit
        self.action_name = action_name
        self.client()

    def client(self):
        rospy.loginfo("client, waiting for action server")
        self.client_obj = actionlib.SimpleActionClient(
            self.action_name, pp_singleAction)
        self.client_obj.wait_for_server()

        # path: [robot_coords, robot_nodes, robot_dirs_deg, robot_path_lens]
        robot_coords = self.path[0]
        robot_nodes = self.path[1]
        robot_dirs_deg = self.path[2]
        robot_path_lens = self.path[3]

        # creating pose2D array from path data
        c_robot_nodes = len(robot_nodes)
        pose2D_array = [[] for i in range(c_robot_nodes)]
        for i in range(c_robot_nodes):
            temp = Pose2D()
            temp.x = robot_coords[i][0]*self.path_unit
            temp.y = robot_coords[i][1]*self.path_unit
            temp.theta = robot_dirs_deg[i]
            pose2D_array[i] = temp

        # create goal object of type [pp_pathGoal] for action server
        goal = pp_singleGoal()
        goal.poses = pose2D_array
        goal.robot_nodes = robot_nodes
        goal.robot_path_lens = [robot_path_lens[i] *
                                self.path_unit for i in range(c_robot_nodes-1)]

        rospy.loginfo("client, sending goal to action server")
        self.client_obj.send_goal(goal)


if __name__ == '__main__':
    rospy.init_node('spp_action_client')
    Client()
