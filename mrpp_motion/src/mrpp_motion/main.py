#! /usr/bin/env python

import sys
import rospy
from parameters import Params
from robot_path import robot_path
from motion_ac_client import Client
from motion_ac_server import MotionActionServer
from mrpp_dsl.create_mrdsl_model import CreateDstarLiteModel

# settings
# path strategy: 'summery', ''
path_unit = 0.5
path_strategy = ""

# # #input args
# # args: from_database, warehouse, path_unit
# for i in range(0, len(sys.argv)):
#     if sys.argv[i] == '-path_unit':
#         path_unit = float(sys.argv[i+1])


# ros node
rospy.init_node("MRPP", anonymous=True)

# calculate paths by mrpp_dsl
[paths, robot_count] = robot_path(path_strategy, path_unit)

# action servers
action_params = []
for ir in range(robot_count):
    name_s = '/r' + str(ir)
    action_params.append(Params())
    action_params[ir].set_name_space(name_s)

    MotionActionServer(action_params[ir])
    rospy.sleep(0.1)

# calling action clients
ac_client = [None for i in range(robot_count)]
r_state = [None for i in range(robot_count)]

for ir in range(robot_count):
    ac_client[ir] = Client(action_params[ir].action_name, paths[ir], path_unit)
    r_state[ir] = ac_client[ir].client_obj.get_state()

# checking states and getting results
s_flag = [True for i in range(robot_count)]
while any([s < 2 for s in r_state]):
    for ir in range(robot_count):
        r_state[ir] = ac_client[ir].client_obj.get_state()
        if s_flag[ir] and r_state[ir] >= 2:
            rospy.loginfo("Main: " + str(ac_client[ir].client_obj.get_result()))
            s_flag[ir] = False
        rospy.sleep(0.2)

rospy.loginfo("Main function finished.")
