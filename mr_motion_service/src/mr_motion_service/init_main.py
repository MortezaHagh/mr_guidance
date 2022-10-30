#! /usr/bin/env python

import rospy
from copy import copy
from gv_handle import GVHandler
import matplotlib.pyplot as plt
from mr_settings import Settings 
from plot_model import plot_model
from create_mrdsl_model import CreateDstarLiteModel
from init_robot_service_server import InitRobotService
# from conversion.results_json import dict_to_json, obj_to_json
# from conversion.results_yaml import dict_to_yaml, json_to_yaml

# # Create Shared Model
setting = Settings()

model = CreateDstarLiteModel(setting)
model2 = copy(model)

# # model for parameter
GV = model.GV
delattr(model, 'GV')
# delattr(model2, 'GV')
# delattr(model2, 'map')
# delattr(model2, 'obst')
# delattr(model2, 'nodes')

# # init ros node
rospy.init_node("init")
rate = rospy.Rate(5)

# # GV parameter and class
# rospy.set_param('GV', GV)
gv_obj = GVHandler(GV, model)


# # init_robot service server -----------
print("Initializing Central Service Server (init_robot_srv) for adding robots ... ")
rsrv = InitRobotService(model, gv_obj)

while not rospy.is_shutdown():
    gv_obj.pub_gv()
    rate.sleep()


# -------------------- print ---------------------

# # result
# print(rsrv.robots_id)
# print(rsrv.robot_count)
# print(rsrv.robots[0].pred_path)

# --------------------- plot --------------------

# # plot
# fig, ax = plot_model(model, rsrv.robots)
# plot_solution(paths, ax)
# plt.show()

# --------------------- json --------------------

# # to json
# json_setting_name = '/home/morteza/catkin_ws/src/roboware_1/mr_motion_service/config/json_setting'
# json_setting = dict_to_json(setting, json_setting_name)
# json_model_name = '/home/morteza/catkin_ws/src/roboware_1/mr_motion_service/config/json_model'
# json_model = obj_to_json(model2, json_model_name)

# # to yaml
# yaml_setting_name = '/home/morteza/catkin_ws/src/roboware_1/mr_motion_service/config/yaml_setting'
# yaml_setting = dict_to_yaml(setting, yaml_setting_name)
# json_model_name = '/home/morteza/catkin_ws/src/roboware_1/mr_motion_service/config/json_model.json'
# yaml_model_name = '/home/morteza/catkin_ws/src/roboware_1/mr_motion_service/config/yaml_model'
# yaml_model = json_to_yaml(json_model_name, yaml_model_name)

# # plotting
# plot_model(model)
# plt.show()
