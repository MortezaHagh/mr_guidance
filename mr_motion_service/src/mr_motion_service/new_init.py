#! /usr/bin/env python

import json
import rospy
import rospkg
from copy import copy
from gv_handle import GVHandler
import matplotlib.pyplot as plt
from mr_settings import Settings 
from plot_model import plot_model
from create_mrdsl_model import CreateDstarLiteModel
from init_robot_service_server import InitRobotService
# from conversion.results_json import dict_to_json, obj_to_json
# from conversion.results_yaml import dict_to_yaml, json_to_yaml
from results import Results
from spawn_map import Spawning
from  send_goals import SendGoal
from broadcaster import BroadCast
from call_init_services import call_init_service


class InitMain(object):
    def __init__(self):

        # # result
        self.test_id = 11 #r14
        self.test = "T" + str(self.test_id) #+"_2"
        rospack = rospkg.RosPack()
        pkg_path = rospack.get_path('apf')
        self.pred = pkg_path + "/results/"
        self.dir_p = self.pred + self.test + "/mdsl_paths.json"
        self.dir_t = self.pred + self.test + "/mdsl_times.json"
        self.dir_f = self.pred + self.test + "/mdsl_paths"

        # # Create Shared Model
        setting = Settings()
        setting.map_id = -1
        setting.res_len = 4
        setting.pred_len = 100
        self.paths = {}
        self.times = {}
        self.angles = {}
        
        model = CreateDstarLiteModel(setting)
        model2 = copy(model)
        self.model = model

        # spawn
        Spawning(model)

        # # model for parameter
        GV = model.GV
        delattr(model, 'GV')

        # ros
        rate = rospy.Rate(5)
        rospy.on_shutdown(self.shutdown_hook)

        # # GV parameter and class
        gv_obj = GVHandler(GV, model)

        # # init_robot service server ------------------------------------------------------
        print("Initializing Central Service Server (init_robot_srv) for adding robots ... ")
        self.rsrv = InitRobotService(model, gv_obj)
        
        # ------------------------- call_init_service - SendGoal - status---------
        
        # # tf broadcasters
        # for i in self.model.robots_i.ids:
        #     BroadCast(i)
        # rate.sleep()
        
        # calling services
        call_init_service(self.model.robots_i.ids)
        rate.sleep()

        # send goals
        clients = SendGoal(self.model.robots_i)
        
        # status checking
        status = [c.get_state() for c in clients.clients]
        s_flags = [s<2 for s in status]
        while (not rospy.is_shutdown()) and (any(s_flags)):
            gv_obj.pub_gv()
            rate.sleep()
            status = [c.get_state() for c in clients.clients]
            s_flags = [s<2 for s in status]
        print(" -----------------------")
        print("Mission Accomplished.")
        print(" -----------------------")

        # --------------------------------- results ---------------------
        # paths and times
        for i, ac in enumerate(self.rsrv.actions):
            self.paths[i] = [ac.x, ac.y]
            self.times[i] = ac.time
            self.angles[i] = ac.z
        
        Results(self.paths, self.times, self.angles, setting.path_unit, self.test_id)
        self.data()
        self.plotting()
    # ------------------------------------------------------------------

    def data(self):
        with open(self.dir_p, "w") as outfile:
            json.dump(self.paths, outfile)
        with open(self.dir_t, "w") as outfile:
            json.dump(self.times, outfile)

    def plotting(self):
        fig, ax = plot_model(self.model, self.rsrv.robots)
        colors = plt.cm.get_cmap('rainbow', len(self.paths))
        for k, v in self.paths.items():
            ax.plot(v[0], v[1], color=colors(k))
        plt.savefig(self.dir_f+".png", format="png")
        plt.show()


    def shutdown_hook(self):
        
        # print result
        print(self.rsrv.robot_count)

        # # paths and times
        # for i, ac in enumerate(self.rsrv.actions):
        #     self.paths[i] = [ac.x, ac.y]
        #     self.times[i] = ac.time
        
        # self.data()
        # self.plotting()

        # print("------------------------------------")
        # print(" ----- shutting down from main -----")

        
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
