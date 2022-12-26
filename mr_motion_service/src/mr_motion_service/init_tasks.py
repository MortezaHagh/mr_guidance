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
        self.test_id = 27 #r14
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
        setting.pred_len = 10
        self.paths = {}
        self.times = {}
        self.times1 = {}
        self.times2 = {}
        self.times3 = {}
        self.angles = {}
        self.r_tasks = {}
        self.task_counts = []
        
        model = CreateDstarLiteModel(setting)
        model2 = copy(model)
        self.model = model

        # tasks
        self.load_tasks()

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
        
        # calling services
        call_init_service(self.model.robots_i.ids)
        rate.sleep()

        # send goals
        clients = SendGoal(self.model.robots_i)
        
        # status checking and assign new goal
        while (not rospy.is_shutdown() and self.task_it<100):
            for i, c in enumerate(clients.clients):
                if c.get_state()>=2:
                    print("==================================")
                    print("i ",i, self.task_it)
                    xx = self.tasks['x'][self.task_it]
                    yy = self.tasks['y'][self.task_it]
                    # c.cancel_all_goals()
                    rospy.sleep(1)
                    clients.send_new_goal(i, xx, yy)
                    self.task_it +=1
            gv_obj.pub_gv()
            rate.sleep()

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
            self.task_counts.append(ac.task_count)
            print("----------", ac.task_count)
            # xr = [item for sublist in ac.x for item in sublist]
            # yr = [item for sublist in ac.y for item in sublist]
            # zr = [item for sublist in ac.z for item in sublist]
            self.paths[i] = [ac.x, ac.y]
            self.times[i] = ac.time
            self.times1[i] = ac.time1
            self.times2[i] = ac.time2
            self.times3[i] = ac.time2
            self.angles[i] = ac.z
            self.r_tasks[i] = ac.task_count
            # print("zr", zr)
        
        try:
            for i, ac in enumerate(self.rsrv.actions):
                self.times3[i][0:0] =  [ac.time1[0]]
        except:
            pass

        self.time0 = {"tasks": self.r_tasks,"time": self.times,"time1": self.times1, "time2": self.times2, "time3": self.times3}
        
        self.data()
        self.plotting()
    # ------------------------------------------------------------------

    def load_tasks(self):
        rospack = rospkg.RosPack()
        pkg_path = rospack.get_path('mr_motion_service')
        save_path = pkg_path + '/config/' + 'tasks3.json'
        with open(save_path, "r") as outfile:
            self.tasks = json.load(outfile)
        
        for i in range(self.model.robots_i.robot_count):
            self.model.robots_i.xs.append(self.tasks['x'][i]) 
            self.model.robots_i.ys.append(self.tasks['y'][i])
            self.model.robots_i.xt.append(self.tasks['x'][i+self.model.robots_i.robot_count])
            self.model.robots_i.yt.append(self.tasks['y'][i+self.model.robots_i.robot_count]) 
        self.task_it = self.model.robots_i.robot_count*2
            

    def data(self):
        with open(self.dir_p, "w") as outfile:
            json.dump(self.paths, outfile)
        with open(self.dir_t, "w") as outfile:
            json.dump(self.time0, outfile)

    def plotting(self):
        fig, ax = plot_model(self.model, self.rsrv.robots)
        colors = plt.cm.get_cmap('rainbow', len(self.paths))
        for k, v in self.paths.items():
            ax.plot(v[0], v[1], color=colors(k))
        plt.savefig(self.dir_f+".png", format="png")
        plt.show()


    def shutdown_hook(self):
        pass
        # paths and times
        # for i, ac in enumerate(self.rsrv.actions):
        #     self.task_counts.append(ac.task_count)
        #     print("----------", ac.task_count)
        #     # xr = [item for sublist in ac.x for item in sublist]
        #     # yr = [item for sublist in ac.y for item in sublist]
        #     # zr = [item for sublist in ac.z for item in sublist]
        #     self.paths[i] = [ac.x, ac.y]
        #     self.times[i] = ac.time
        #     self.times1[i] = ac.time1
        #     self.times2[i] = ac.time2
        #     self.angles[i] = ac.z
        #     # print("zr", zr)
        # self.time0 = {"time": ac.time,"time1": ac.time1, "time2": ac.time2}
        
        # self.data()
        # self.plotting()


if __name__ == "__main__":
    
    # init ros node
    rospy.init_node("init")

    init = InitMain()
