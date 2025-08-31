#! /usr/bin/env python

import tf
import json
import rospkg
from geometry_msgs.msg import Pose, Point, Quaternion
# from numpy import deg2rad


class SimWorldData(object):
    """Initialize the robots and obstacles data for the simulation environment.
    """

    # obstacles: dict
    # path_unit: float
    # robots_poses: list[Pose]
    # robots_count: int
    # ids: list[int]

    def __init__(self, method, path_unit=0.5):

        # package path
        rospack = rospkg.RosPack()
        self.pkg_path = rospack.get_path('init_sim')

        # data
        self.obstacles = {'x': [], 'y': '', 'count': 0}
        self.path_unit = path_unit
        self.robots_poses = []
        self.robots_count = 1
        self.ids = []

        # initializing method
        if method == 'multi_custome':
            self.multi_custome()
        elif method == 'multi_json':
            self.multi_json()

    def multi_custome(self):
        robots_count = 3
        self.robots_count = robots_count
        xx = [1, 2, 3]
        yy = [1, 2, 3]
        yaws = [0, 0, 0]
        self.ids = [i for i in range(robots_count)]
        self.robots_poses = self.create_poses(robots_count, xx, yy, yaws)

    def multi_json(self):
        # read obstacles json file
        with open(self.pkg_path+'/src/spawn_service/jsonObst.json', 'r') as f:
            obsts = json.load(f)
        # scale obstacles positions
        x = [ox*self.path_unit for ox in obsts['x']]
        y = [oy*self.path_unit for oy in obsts['y']]
        self.obstacles = {'x': x, 'y': y, 'count': obsts['count']}

        # read robots json file
        with open(self.pkg_path+'/src/spawn_service/jsonRobots.json', 'r') as f:
            robots = json.load(f)
        robots_count = len(robots)
        self.robots_count = robots_count
        # scale robots positions
        xx = [r['xs']*self.path_unit for r in robots]
        yy = [r['ys']*self.path_unit for r in robots]
        yaws = [r['heading'] for r in robots]
        self.ids = [i for i in range(self.robots_count)]
        # create robot poses
        self.robots_poses = self.create_poses(robots_count, xx, yy, yaws)

    def create_poses(self, robots_count, x, y, yaw):
        robots_poses = [Pose() for n in range(robots_count)]
        for rd in range(robots_count):
            theta = tf.transformations.quaternion_from_euler(0, 0, yaw[rd])
            robots_poses[rd].position = Point(x[rd], y[rd], 0)
            robots_poses[rd].orientation = Quaternion(*theta)
        return robots_poses


if __name__ == '__main__':
    obj = SimWorldData('multi_json', '', '')
    print(obj.obstacles)
