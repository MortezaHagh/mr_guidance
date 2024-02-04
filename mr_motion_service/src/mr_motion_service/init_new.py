#! /usr/bin/env python

import json
import rospy
import rospkg
from copy import copy
from results import Results
from spawn_map import Spawning
from gv_handle import GVHandler
from send_goals import SendGoal
from broadcaster import BroadCast
import matplotlib.pyplot as plt
from plot_model import plot_model
from mrpp_dsl.config import Config
from call_init_services import call_init_service
from init_robot_service_server import InitRobotService
from mrpp_dsl.create_mrdsl_model import CreateDstarLiteModel


class InitMain(object):
    def __init__(self):

        # ros
        self.rate = rospy.Rate(5)
        rospy.on_shutdown(self.shutdown_hook)

        # initialize
        self.initialize()

        # Create Shared Model
        self.gen_model()

        # GV and model for parameter
        GV = self.model.GV
        delattr(self.model, 'GV')

        # GV parameter and class
        self.gv_obj = GVHandler(GV, self.model)

        # spawn
        Spawning(self.model)

        # init_robot service server ------------------------------------------------------
        self.CentralService = InitRobotService(self.model, self.gv_obj)

        # # broadcasters
        # self.tf_broadcasters()

        # calling services
        call_init_service(self.model.robots_i.ids)

        # send goals
        self.clients = SendGoal(self.model.robots_i)

        # status checking
        self.chack_status()

        # results
        self.final_results()

    def initialize(self):
        # result
        self.test_id = 22
        self.test_name = "T" + str(self.test_id)
        rospack = rospkg.RosPack()
        pkg_path = rospack.get_path('mr_motion_service')
        self.result_path = pkg_path + "/results/Test1"
        self.dir_fig = self.result_path + self.test_name + "/mdsl_paths"
        self.dir_time = self.result_path + self.test_name + "/mdsl_times.json"
        self.dir_path = self.result_path + self.test_name + "/mdsl_paths.json"
        self.config_path = pkg_path + "/config/config.json"

        # preallocation
        self.res_paths = {}
        self.res_times = {}
        self.res_angles = {}

    def gen_model(self):
        settings = Config(self.config_path)
        self.settings = settings
        model = CreateDstarLiteModel(settings)
        self.model = model
        # model2 = copy(model)

    def tf_broadcasters(self):
        for i in self.model.robots_i.ids:
            BroadCast(i)
        self.rate.sleep()

    def chack_status(self):
        status = [c.get_state() for c in self.clients.clients]
        s_flags = [s < 2 for s in status]
        while (not rospy.is_shutdown()) and (any(s_flags)):
            self.gv_obj.pub_gv()
            self.rate.sleep()
            status = [c.get_state() for c in self.clients.clients]
            s_flags = [s < 2 for s in status]

        print(" -----------------------")
        print("Mission Accomplished.")
        print(" -----------------------")

    def final_results(self):
        for i, ac in enumerate(self.CentralService.actions):
            self.res_paths[i] = [ac.x, ac.y]
            self.res_times[i] = ac.time
            self.res_angles[i] = ac.z

        Results(self.res_paths, self.res_times, self.res_angles,
                self.settings.path_unit, self.test_id)
        self.data()
        self.plotting()

    def data(self):
        with open(self.dir_path, "w") as outfile:
            json.dump(self.res_paths, outfile)
        with open(self.dir_time, "w") as outfile:
            json.dump(self.res_times, outfile)

    def plotting(self):
        fig, ax = plot_model(self.model, self.CentralService.robots)
        colors = plt.cm.get_cmap('rainbow', len(self.res_paths))
        for k, v in self.res_paths.items():
            ax.plot(v[0], v[1], color=colors(k))
        plt.savefig(self.dir_fig+".png", format="png")
        plt.show()

    def shutdown_hook(self):
        print("Shutting down from main ... ", self.CentralService.robot_count)


if __name__ == "__main__":

    # init ros node
    rospy.init_node("init")
    init = InitMain()
