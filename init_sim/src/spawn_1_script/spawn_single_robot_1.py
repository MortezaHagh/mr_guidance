#! /usr/bin/env python3

import rospy
import rospkg
from initial_db import Initialize
from spawn_robot import SpawnModel

# # settings
# method: single_sys, multi_sys, multi_custome, multi_json
# stype: db, sql, ''
stype = ''
path_unit = 0.5
warehouse = 'test'
method = 'multi_custome'

# # get data
init_obj = Initialize(method, stype, path_unit, warehouse)
robot_initial = init_obj.robots_initial[0]
id = init_obj.id[0]

# ros init
rospy.init_node('spawn_single_robot')
rospack = rospkg.RosPack()
pkg_path = rospack.get_path('init_sim')

# robot model
model_name = 'turtlebot3_'+str(id)
with open(pkg_path+'/models/TB3_model.urdf', 'r') as file:
    robot_file = file.read()

# spawn parameters
param_name = 'robot_description_'+str(id)
rospy.set_param(param_name, robot_file)
robot_namespace = ''
# rospy.set_param('tf_prefix', '/r1')


# spawn robot
sm = SpawnModel(model_name, param_name, robot_initial, robot_namespace)
sm.get_parameters()
sm.callSpawnService()
if sm.bond:
    rospy.on_shutdown(sm.callDeleteService)
    rospy.spin()
