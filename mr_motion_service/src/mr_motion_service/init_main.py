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

class InitMain(object):
    def __init__(self):

        # # Create Shared Model
        setting = Settings()

        model = CreateDstarLiteModel(setting)
        model2 = copy(model)
        self.model = model

        # # model for parameter
        GV = model.GV
        delattr(model, 'GV')

        # ros
        rate = rospy.Rate(5)
        rospy.on_shutdown(self.shutdown_hook)

        # # GV parameter and class
        gv_obj = GVHandler(GV, model)

        # # init_robot service server -----------
        print("Initializing Central Service Server (init_robot_srv) for adding robots ... ")
        self.rsrv = InitRobotService(model, gv_obj)

        while not rospy.is_shutdown():
            gv_obj.pub_gv()
            rate.sleep()


    def shutdown_hook(self):
        
        # print result
        print(self.rsrv.robot_count)

        # plot
        fig, ax = plot_model(self.model, self.rsrv.robots)
        colors = plt.cm.get_cmap('rainbow', len(self.rsrv.actions))
        for i, ac in enumerate(self.rsrv.actions):
            ax.plot(ac.x, ac.y, color=colors(i))

        plt.show()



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


if __name__ == "__main__":
    
    # init ros node
    rospy.init_node("init")
    init = InitMain()