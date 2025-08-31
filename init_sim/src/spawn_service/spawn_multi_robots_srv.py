#! /usr/bin/env python

import rospy
import rospkg
from gazebo_msgs.srv import SpawnModel
from simulaiton_world_data import SimWorldData

# # settings
path_unit = 0.5
method = "multi_json"  # multi_custome, multi_json

# get simulation data
sim_data = SimWorldData(method, path_unit)
robots_initial = sim_data.robots_poses
robots_count = sim_data.robots_count

# ros init
rospy.init_node("spawn_multi_robots")
rospack = rospkg.RosPack()
pkg_path = rospack.get_path('init_sim')

# spawn service
print("Waiting for gazebo services...")
rospy.wait_for_service("gazebo/spawn_urdf_model")
spawn_model_srv = rospy.ServiceProxy("gazebo/spawn_urdf_model", SpawnModel)

# robot file
with open(pkg_path+'/models/TB3_model.urdf', 'r') as file:
    robot_file = file.read()

# spawn robots
name = 'robot'
reference_frame = 'world'

for rd in range(robots_count):
    id = sim_data.ids[rd]
    model_name = name+str(id)
    robot_namespace = '/r'+str(id)
    rospy.set_param('tf_prefix', '/r'+str(id))
    spawn_model_srv(model_name, robot_file, robot_namespace, robots_initial[rd], reference_frame)
    rospy.sleep(0.2)
