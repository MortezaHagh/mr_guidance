#! /usr/bin/env python

import rospy
from copy import copy
import matplotlib.pyplot as plt
from plot_model import plot_model
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid 
from create_mrdsl_model import CreateDstarLiteModel
from init_robot_service_server import InitRobotService
# from conversion.results_json import dict_to_json, obj_to_json
# from conversion.results_yaml import dict_to_yaml, json_to_yaml

class MyGV(object):
    def __init__(self, gv, model):
        self.GV = gv
        self.lock = False

        # gv publisher
        map = OccupancyGrid()
        map.header.frame_id = "map"
        map.info.width = model.map.nx
        map.info.height = model.map.ny    
        map.info.origin.position = Point(-0.25,-0.25,0) 
        map.info.origin.orientation.w = 1
        map.info.resolution = 0.5

        msize = model.map.nx * model.map.ny
        maplist = [2 for i in range(msize)]
        map.data = maplist
        self.map = map
        self.map_pub = rospy.Publisher("/map", OccupancyGrid, queue_size=10)

    def pub_gv(self):
        for i, m in enumerate(self.GV):
            if m==-1:
                self.map.data[i]=100
            elif m==0:
                pass
            else:
                self.map.data[i] = m*10

        self.map_pub.publish(self.map)


# # Create Shared Model
# dist_type: manhattan or euclidean
# expand_method: random or heading
setting = {'adj_type': '4adj', 'dist_type': 'manhattan', 'dist_type2': 'manhattan',
           'expand_method': 'heading', 'res_len': 3, 'pred_len': 100, 'edge_time': 6,
           'map_id': 1, 'path_unit': 0.5}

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
gv_obj = MyGV(GV, model)


# # init_robot service server
print("Initializing Central Service Server (init_robot_srv) for adding robots ... ")
rsrv = InitRobotService(model, gv_obj)


while not rospy.is_shutdown():
    gv_obj.pub_gv()
    rate.sleep()


# ---------------------------------------------

# # result
print(rsrv.robots_id)
print(rsrv.robot_count)
print(rsrv.robots[0].pred_path)

# ---------------------------------------------

# # plot
# fig, ax = plot_model(model, rsrv.robots)
# plot_solution(paths, ax)
# plt.show()

# ---------------------------------------------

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
