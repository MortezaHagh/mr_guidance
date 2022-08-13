#! /usr/bin/env python3

import rospy
import rospkg
from initialize import Initialize
from gazebo_msgs.srv import SpawnModel

# # settings
# method: single_sys, multi_sys, multi_custome, multi_json
# stype: db, sql, ''
stype = ''
path_unit = 0.5
warehouse = 'test'
method = 'multi_custome'

# get data
# method: single_sys, multi_sys, multi_custome, multi_json
init_obj = Initialize(method, stype, path_unit, warehouse)
robot_initial = init_obj.robots_initial
id = init_obj.id

# ros init
rospy.init_node("spawn_robot")
rospack = rospkg.RosPack()
pkg_path = rospack.get_path('init_sim')

# spawn service
print("Waiting for gazebo services...")
rospy.wait_for_service("gazebo/spawn_urdf_model")
spawn_model = rospy.ServiceProxy("gazebo/spawn_urdf_model", SpawnModel)

# robot file
with open(pkg_path+'/models/TB3_model.urdf', 'r') as file:
    robot_file = file.read()

# spawn robot
robot_namespace = '/r1'
model_name = 'robot1'
reference_frame = 'world'
rospy.set_param('tf_prefix', '/r'+'1')
spawn_model(model_name, robot_file, robot_namespace,
            robot_initial[0], reference_frame)
