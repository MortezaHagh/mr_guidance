#! /usr/bin/env python3

# pyright: reportMissingImports=false

import time
from mrpp_dsl.final_path import Path
from mrpp_dsl.adapted_dstarlite import adapted_dstarlite


class MotionPlanning(object):
    def __init__(self, inp):
        self.inp = inp

        self.actions = []
        self.res_path = []
        # self.

        is_complete = 0

        while is_complete<2:
            self.adapted_dstarlite()



# def main(model):

#     # [open, robots, update_list] = initialize(model)

#     is_complete = 0

#     # multirobot D*Lite PP
#     while is_complete<2:

#         # adapted MR DstarLite
#         [model, open, robot, is_complete] = adapted_dstarlite(
#             model, open, robot, is_complete)

#         # update Robot list
#         if is_complete == 2:
#             pass

#         # failure check

#     # path data
#     paths = Path(model, robot)

#     # return paths, run_times, model.robot_count
