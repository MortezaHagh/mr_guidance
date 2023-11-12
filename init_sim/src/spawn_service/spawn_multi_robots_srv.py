#! /usr/bin/env python

import rospy
import rospkg
from initialize import Initialize
from gazebo_msgs.srv import SpawnModel

# # settings
path_unit = 0.5
method = "multi_json" # multi_custome, multi_json

# # get data
init_obj = Initialize(method, path_unit)
robots_initial = init_obj.robots_initial
robots_count = init_obj.robots_count

# ros init
rospy.init_node("spawn_multi_robots")
rospack = rospkg.RosPack()
pkg_path = rospack.get_path('init_sim')

# spawn service
print("Waiting for gazebo services...")
rospy.wait_for_service("gazebo/spawn_urdf_model")
spawn_model = rospy.ServiceProxy("gazebo/spawn_urdf_model", SpawnModel)

# robot file
with open(pkg_path+'/models/TB3_model.urdf', 'r') as file:
    robot_file = file.read()

# spawn robots
name = 'robot'
reference_frame = 'world'

for rd in range(robots_count):
    id = init_obj.id[rd]
    model_name = name+str(id)
    robot_namespace = '/r'+str(id)
    rospy.set_param('tf_prefix', '/r'+str(id))
    spawn_model(model_name, robot_file, robot_namespace, robots_initial[rd], reference_frame)
    rospy.sleep(0.2)
