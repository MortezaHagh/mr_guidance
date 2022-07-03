#! /usr/bin/env python3

import sys
import rospy
from my_client import Client
from parameters import Params
from robot_path import robot_path
from motion_server import MotionAction

# settings
# path strategy: 'summery', ''
path_unit = 0.5
path_strategy = ''
warehouse = 'DKN'
from_database = False

# #input args
# args: from_database, warehouse, path_unit
for i in range(0, len(sys.argv)):
    if sys.argv[i] == '-from_database':
        if sys.argv[i+1] == 'True':
            from_database = True
        else:
            from_database = False

    if sys.argv[i] == '-warehouse':
        warehouse = sys.argv[i+1]

    if sys.argv[i] == '-path_unit':
        path_unit = float(sys.argv[i+1])

# create model
model_settings = {'adj_type': '4adj', 'dist_type': 'manhattan',
                  'expand_method': 'heading', 'res_len': 1}

if from_database:
    from mrpp_mh.CreateModel_MRPP_sys_1 import CreateModel
    xy = {'cynor': [5, 5], 'swimbot': [5, 1]}
    model = CreateModel(warehouse, xy)
else:
    from mrpp_dsl.create_mrdsl_model import CreateDstarLiteModel
    model = CreateDstarLiteModel(model_settings)


# ros node
rospy.init_node("MRPP", anonymous=True)

# calculate paths by mrpp_dsl
[paths, robot_count] = robot_path(model, path_strategy, path_unit)

# action servers
action_params = []
for nr in range(robot_count):
    name_s = '/t' + str(nr)
    action_params.append(Params())
    action_params[nr].set_name_space(name_s)

    MotionAction(action_params[nr])
    rospy.sleep(0.1)

# # calling action clients
# ac_client = [0 for i in range(robot_count)]
# r_state = [0 for i in range(robot_count)]

# for nr in range(robot_count):
#     robot_data = [data[i][nr] for i in range(len_data)]
#     ac_client[nr] = Client(init_params[nr].action_name, robot_data, path_unit)
#     r_state[nr] = ac_client[nr].client_obj.get_state()

# # checking states and getting results
# s_flag = [True for i in range(robot_count)]
# while any([s < 2 for s in r_state]):
#     for nr in range(robot_count):
#         r_state[nr] = ac_client[nr].client_obj.get_state()
#         if s_flag[nr] and r_state[nr] >= 2:
#             rospy.loginfo(
#                 "Main: " + str(ac_client[nr].client_obj.get_result()))
#             s_flag[nr] = False
#         rospy.sleep(0.2)

print(paths[1].__dict__)
rospy.loginfo("Main function finished.")
