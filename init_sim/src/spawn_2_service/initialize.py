#! /usr/bin/env python

import tf
import json
import rospkg
from numpy import deg2rad
from geometry_msgs.msg import Pose, Point, Quaternion


class Initialize(object):

    def __init__(self, method, stype, path_unit=0.5, warehouse='test'):

        rospack = rospkg.RosPack()
        self.pkg_path = rospack.get_path('init_sim')

        self.obsts = {'x': [], 'y': '', 'count': 0}
        self.warehouse_name = warehouse
        self.path_unit = path_unit
        self.robots_data = []
        self.robots_count = 1
        self.id = []
        
        if stype == 'db':
            sysfunc = self.system_db()
        elif stype == 'sql':
            sysfunc = self.system_sql()
        else:
            pass

        # robots_initial
        if method == 'single_sys':
            sysfunc()
            self.single_sys()
        elif method == 'multi_sys':
            sysfunc()
            self.multi_sys()
        elif method == 'multi_custome':
            self.multi_custome()
        elif method == 'multi_json':
            self.multi_json()

    # -------------------------------------------------------------------------------------------- #

    def multi_custome(self):
        robots_count = 3
        self.robots_count = robots_count
        xx = [1, 2, 3]
        yy = [1, 2, 3]
        YY = [0, 0, 0]
        self.id = [i for i in range(robots_count)]
        self.robots_initial = self.robots_initialize(robots_count, xx, yy, YY)
        

    def single_sys(self):
        robot_data = self.robots_data[0]
        self.id = robot_data['id']
        print('robot id: ', str(self.id))
        # robot_data = next(rd for rd in robots_data if rd['id']==id)

        # Pose data
        xx = [robot_data['position']['x']*self.path_unit/100]
        yy = [robot_data['position']['y']*self.path_unit/100]
        Y = robot_data['position']['theta']
        YY = [deg2rad(float(Y))]
        robots_initial = self.robots_initialize(1, xx, yy, YY)
        self.robots_initial = robots_initial[0]


    def multi_sys(self):
        robots_data = self.robots_data
        xx = [r['position']['x']*self.path_unit/100 for r in robots_data]
        yy = [r['position']['y']*self.path_unit/100 for r in robots_data]
        YY = [deg2rad(float(r['position']['theta'] for r in robots_data))]

        for rd in range(self.robots_count):
            self.id.append(robots_data[rd]['id'])

        self.robots_initial = self.robots_initialize(
            self.robots_count, xx, yy, YY)


    def system_db(self):
        from roboware_db.initial_system import RosInitial
        sys_db = RosInitial()

        # warehouse
        warehouses = sys_db.warehouses
        warehouse_name = self.warehouse_name
        warehouse = next(w for w in warehouses if w['name'] == warehouse_name)
        warehouse_id = warehouse['id']

        # get robots data
        robots_data = sys_db.robots
        robots_data = [
            rd for rd in robots_data if rd["warehouse_id"] == warehouse_id]
        robots_count = len(robots_data)

        self.robots_data = robots_data
        self.robots_count = robots_count

    def system_sql(self):
        from sql_handlers.services.robot_service import RobotService
        from sql_handlers.services.warehouse_service import WarehouseService

        # warehouse
        warehouse_name = self.warehouse_name
        warehouses = WarehouseService.getAll()
        warehouse = next(w for w in warehouses if w.name == warehouse_name)
        warehouse_id = warehouse.id

        # get robots data
        robots_data = RobotService.getByWarehouseId(warehouse_id)
        robots_count = len(robots_data)

        self.robots_data = robots_data
        self.robots_count = robots_count

    # -------------------------------------- multi_json  ------------------------------------- #

    def multi_json(self):
        # obstacles
        with open(self.pkg_path+'/src/spawn_2_service/jsonObst.json', 'r') as f:
            obsts = json.load(f)
        x = [ox*self.path_unit for ox in obsts['x']]
        y = [oy*self.path_unit for oy in obsts['y']]
        self.obsts = {'x': x, 'y': y, 'count': obsts['count']}

        # robots
        with open(self.pkg_path+'/src/spawn_2_service/jsonRobots.json', 'r') as f:
            robots = json.load(f)

        robots_count = len(robots)
        self.robots_count = robots_count
        xx = [r['xs']*self.path_unit for r in robots]
        yy = [r['ys']*self.path_unit for r in robots]
        YY = [r['heading'] for r in robots]
        self.id = [i+1 for i in range(self.robots_count)]
        self.robots_initial = self.robots_initialize(robots_count, xx, yy, YY)

    # -------------------------------------- robots_initialize  -------------------------------- #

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
