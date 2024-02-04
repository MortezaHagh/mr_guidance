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

        # tasks
        self.load_tasks()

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

        # status checking and assign new goal
        self.assign_goal()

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
        self.res_times1 = {}
        self.res_times2 = {}
        self.res_times3 = {}
        self.task_counts = []
        self.r_tasks = {}

    def gen_model(self):
        settings = Config(self.config_path)
        self.settings = settings
        model = CreateDstarLiteModel(settings)
        self.model = model
        # model2 = copy(model)

    def load_tasks(self):
        rospack = rospkg.RosPack()
        pkg_path = rospack.get_path('mr_motion_service')
        save_path = pkg_path + '/config/' + \
            'tasks5_22.json'        # check 4 - final !!!!!!!!!!
        with open(save_path, "r") as outfile:
            self.tasks = json.load(outfile)

        for i in range(self.model.robots_i.robot_count):
            self.model.robots_i.xs.append(self.tasks['x'][i])
            self.model.robots_i.ys.append(self.tasks['y'][i])
            self.model.robots_i.xt.append(
                self.tasks['x'][i+self.model.robots_i.robot_count])
            self.model.robots_i.yt.append(
                self.tasks['y'][i+self.model.robots_i.robot_count])
        self.task_it = self.model.robots_i.robot_count*2
        self.task_n = len(self.tasks['x'])

    def tf_broadcasters(self):
        for i in self.model.robots_i.ids:
            BroadCast(i)
        self.rate.sleep()

    def assign_goal(self):
        while (not rospy.is_shutdown() and self.task_it < self.task_n):       # check 3 !!!!!!!!!!
            for i, c in enumerate(self.clients.clients):
                if c.get_state() >= 2:
                    print("======== new task")
                    print("robot ", i, self.task_it)
                    xx = self.tasks['x'][self.task_it]
                    yy = self.tasks['y'][self.task_it]
                    # c.cancel_all_goals()
                    rospy.sleep(1)
                    self.clients.send_new_goal(i, xx, yy)
                    self.task_it += 1
            self.gv_obj.pub_gv()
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
            self.task_counts.append(ac.task_count)
            self.res_times1[i] = ac.time1
            self.res_times2[i] = ac.time2
            self.res_times3[i] = ac.time2
            self.r_tasks[i] = ac.task_count

        # set time from starting operation
        try:
            for i, ac in enumerate(self.rsrv.actions):
                self.res_times3[i][0:0] = [ac.time1[0]]
        except:
            pass

        self.times_dict = {"tasks": self.r_tasks, "time": self.res_times,
                           "time1": self.res_times1, "time2": self.res_times2, "time3": self.res_times3}

        # save data and plotting
        self.data()
        self.plotting()

    def data(self):
        with open(self.dir_path, "w") as outfile:
            json.dump(self.res_paths, outfile)
        with open(self.dir_time, "w") as outfile:
            json.dump(self.times_dict, outfile)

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
