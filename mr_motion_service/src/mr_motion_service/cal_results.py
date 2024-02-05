#! /usr/bin/env python

import json
import rospkg
import numpy as np


class Results:
    def __init__(self, paths, times, angles, path_unit, test_id, times1=None, times2=None):
        self.paths = paths
        self.times = times
        self.times1 = times1
        self.times2 = times2
        self.lens = []
        self.times = []
        self.angles = []
        self.angles2 = []
        self.total_len = 0
        self.total_time = 0
        self.total_angle = 0
        self.operation_time = 0
        self.headings = []
        self.total_headings = 0
        self.path_unit = path_unit
        self.test_name = "res_" + str(test_id) + ".json"

        #
        for k, v in paths.items():
            self.lens.append(round(self.cal_len(v), 2))
            self.times.append(round(times[k]["operation"], 2))
            self.angles.append(round(sum(angles[k]), 2))
            self.angles2.append(sum(angles[k]))
            self.headings.append(round(self.cal_headings(v), 2))    # change in robots heading based on waypoints

        self.total_len = round(sum(self.lens), 2)
        self.total_time = round(sum(self.times), 2)
        self.operation_time = max(self.times)
        self.total_angle = [round(sum(self.angles2), 2)]
        self.total_angle.append(round(180*self.total_angle[0]/np.pi, 2))
        self.total_headings = [round(sum(self.headings), 2)]
        self.total_headings.append(round(180*self.total_headings[0]/np.pi, 2))

        #
        final_data = {"lens": self.lens, "times": self.times, "total_time": self.total_time,
                      "total_len": self.total_len, "operation_time": self.operation_time,
                      "angles": self.angles, "total_angle": self.total_angle}

        hwading_data = {"headings": self.headings, "total_heading": self.total_headings}
        robot_count = {"robot_count": len(paths)}

        all_data = {**final_data, **hwading_data, **robot_count}

        #
        rospack = rospkg.RosPack()
        pkg_path = rospack.get_path('mr_motion_service')
        save_path = pkg_path + '/results/' + self.test_name
        all_data
        with open(save_path, "w") as outfile:
            json.dump(all_data, outfile, indent=2)
        # with open(save_path, "w") as outfile:
        #     json.dump(final_data, outfile, indent=2)
        #     outfile.write("\n")
        # with open(save_path, "a") as outfile:
        #     json.dump(hwading_data, outfile, indent=2)
        #     outfile.write("\n")
        #     json.dump(robot_count, outfile, indent=2)

    def cal_len(self, p):
        path_len = 0
        for i in range(len(p[0])-1):
            x1 = p[0][i]
            y1 = p[1][i]
            x2 = p[0][i+1]
            y2 = p[1][i+1]
            path_len = path_len + self.distance(x1, x2, y1, y2)
        return path_len*self.path_unit

    def distance(self, x1, x2, y1, y2):
        return round(np.sqrt((x1-x2)**2 + (y1-y2)**2), 2)

    def cal_headings(self, p):
        thetas = [0]
        n = 1
        for i in range(len(p[0])-1):
            x1 = p[0][i*n]
            y1 = p[1][i*n]
            x2 = p[0][i+1]
            y2 = p[1][i+1]
            dx = x2-x1
            dy = y2-y1
            theta = round(np.arctan2(dy, dx), 2)
            if theta < 0:
                theta = theta + 2*np.pi
            thetas.append(theta)
        #
        dif_theta = [abs(self.min_theta_diff(thetas[i+1], thetas[i])) for i in range(len(thetas)-1)]
        dif_theta = sum(dif_theta)
        return dif_theta

    def min_theta_diff(self, a1, a2):
        return np.arctan2(np.sin(a1-a2), np.cos(a1-a2))
