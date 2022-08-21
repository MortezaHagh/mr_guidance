import rospy
import actionlib
from geometry_msgs.msg import Pose2D
from mrpp_motion.msg import MotionAction, MotionGoal, MotionResult


class Client():

    def __init__(self, action_name, path, path_unit):
        self.path = path
        print(path)
        self.path_unit = 1
        self.action_name = action_name
        self.client()

    def client(self):
        rospy.loginfo("client, waiting for action server")
        self.client_obj = actionlib.SimpleActionClient(
            self.action_name, MotionAction)
        self.client_obj.wait_for_server()

        # creating pose2D array from path data
        node_count = len(self.path.nodes)
        pose2D_array = [[] for i in range(node_count)]
        for i in range(node_count):
            temp = Pose2D()
            temp.x = self.path.x[i]*self.path_unit
            temp.y = self.path.y[i]*self.path_unit
            temp.theta = self.path.headings_rad[i]
            pose2D_array[i] = temp

        # action array
        action_array = []
        time_array = []
        for a in self.path.actions:
            action_array.append(a)

        # time array
        time_array = []
        t = 0
        if len(self.path.times) == 1:
            for i in range(len(self.path.actions)):
                time_array.append(t)
                t = t+6
        else:
            for t in self.path.times:
                time_array.append(t)

        # create goal object for action server
        goal = MotionGoal()
        goal.poses = pose2D_array
        goal.actions = action_array
        goal.time = time_array

        rospy.loginfo(self.action_name +
                      " client, sending goal to action server")
        self.client_obj.send_goal(goal)


if __name__ == '__main__':
    rospy.init_node('spp_action_client')
    Client()
