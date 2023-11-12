#! /usr/bin/env python

import tf
import json
import rospkg
from numpy import deg2rad
from geometry_msgs.msg import Pose, Point, Quaternion


class Initialize(object):

    def __init__(self, method, path_unit=0.5):

        rospack = rospkg.RosPack()
        self.pkg_path = rospack.get_path('init_sim')

        self.obsts = {'x': [], 'y': '', 'count': 0}
        self.path_unit = path_unit
        self.robots_data = []
        self.robots_count = 1
        self.id = []
        
        if method == 'multi_custome':
            self.multi_custome()
        elif method == 'multi_json':
            self.multi_json()


    def multi_custome(self):
        robots_count = 3
        self.robots_count = robots_count
        xx = [1, 2, 3]
        yy = [1, 2, 3]
        YY = [0, 0, 0]
        self.id = [i for i in range(robots_count)]
        self.robots_initial = self.robots_initialize(robots_count, xx, yy, YY)
        

    def multi_json(self):
        # obstacles
        with open(self.pkg_path+'/src/spawn_service/jsonObst.json', 'r') as f:
            obsts = json.load(f)
        x = [ox*self.path_unit for ox in obsts['x']]
        y = [oy*self.path_unit for oy in obsts['y']]
        self.obsts = {'x': x, 'y': y, 'count': obsts['count']}

        # robots
        with open(self.pkg_path+'/src/spawn_service/jsonRobots.json', 'r') as f:
            robots = json.load(f)

        robots_count = len(robots)
        self.robots_count = robots_count
        xx = [r['xs']*self.path_unit for r in robots]
        yy = [r['ys']*self.path_unit for r in robots]
        YY = [r['heading'] for r in robots]
        self.id = [i+1 for i in range(self.robots_count)]
        self.robots_initial = self.robots_initialize(robots_count, xx, yy, YY)


    def robots_initialize(self, robots_count, x, y, yaw):
        robots_initial = [Pose() for n in range(robots_count)]
        for rd in range(robots_count):
            theta = tf.transformations.quaternion_from_euler(0, 0, yaw[rd])
            robots_initial[rd].position = Point(x[rd], y[rd], 0)
            orient = Quaternion(*theta)
            robots_initial[rd].orientation = orient
        return robots_initial


if __name__ == '__main__':
    obj = Initialize('multi_json', '', '')
    print(obj.obst)
