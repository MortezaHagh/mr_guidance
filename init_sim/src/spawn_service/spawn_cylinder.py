#! /usr/bin/env python

# import tf
import rospy
import rospkg
from gazebo_msgs.srv import SpawnModel  # , DeleteModel
from geometry_msgs.msg import Pose, Point, Quaternion

# initialize ROS node
rospy.init_node("spawn_cylinder")

# package path
rospack = rospkg.RosPack()
pkg_path = rospack.get_path('init_sim')

# spawn service
print("Waiting for gazebo services ...")
# rospy.wait_for_service("gazebo/delete_model")
rospy.wait_for_service("gazebo/spawn_sdf_model")
print("Got it.")

# delete_model = rospy.ServicePoxy("gazebo/delete_model", DeleteModel)
spawn_model_srv = rospy.ServiceProxy("gazebo/spawn_sdf_model", SpawnModel)

# model file
with open(pkg_path+'/models/cylinder1/model.sdf', 'r') as file:
    model_file = file.read()

# spawn model
model_namespace = ''
model_name = 'cylinder'
reference_frame = 'world'
init_obst_pose = Pose(Point(x=-1, y=0, z=0), Quaternion())
spawn_model_srv(model_name, model_file, model_namespace, init_obst_pose, reference_frame)
