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
robots_initial = init_obj.robots_initial
robots_count = init_obj.robots_count

# start node
rospy.init_node('spawn_multi_robots')
rospack = rospkg.RosPack()
pkg_path = rospack.get_path('init_sim')

# robot model
with open(pkg_path+'/models/TB3_model.urdf', 'r') as file:
    robot_file = file.read()

# spawn robots
for rd in range(robots_count):
    id = init_obj.id[rd]
    model_name = 'turtlebot3_'+str(id)
    param_name = 'robot_description_'+str(id)
    rospy.set_param(param_name, robot_file)
    rospy.set_param('tf_prefix', '/r'+str(id))
    robot_namespace = '/r'+str(id)
    smc = SpawnModel(model_name, param_name,
                     robots_initial[rd], robot_namespace)
    smc.get_parameters()
    smc.callSpawnService()
    rospy.sleep(0.2)

# on shutdown hook
if smc.bond:
    rospy.on_shutdown(smc.callDeleteService)
    rospy.spin()
