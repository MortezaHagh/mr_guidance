#! /usr/bin/env python
import numpy as np
from copy import deepcopy
from mrpp_dsl.config import Config
from mrpp_dsl.mrpp_class_motion import MRPP
from mrpp_dsl.create_mrdsl_model import CreateDstarLiteModel


def remove_wait(paths):
    for r, p in enumerate(paths):
        inds = [0]
        for i, a in enumerate(p.actions):
            if not a == 'wait':
                inds.append(i)
        inds = np.array(inds)
        paths[r].x = paths[r].x[inds]
        paths[r].y = paths[r].y[inds]
        paths[r].nodes = paths[r].nodes[inds]
        paths[r].actions = paths[r].actions[inds]
        paths[r].headings_rad = paths[r].headings_rad[inds]
    return paths


def modify_path(paths):
    for r, p in enumerate(paths):
        inds = []
        i = 0
        while i < len(p.actions):
            flag = False
            if i < len(p.actions)-1 and p.actions[i] == 'move' and p.actions[i+1] == 'move':
                flag = True
            elif i < len(p.actions)-1 and (p.actions[i] in ['wait', 'turn']) and p.actions[i+1] == 'move':
                inds.append(i)
                flag = True
            else:
                inds.append(i)
                i += 1

            if flag:
                while(i < len(p.actions)-1 and p.actions[i+1] == 'move'):
                    i += 1
                inds.append(i)
                i += 1

        inds = np.array(inds)  # list(set(inds))
        paths[r].x = paths[r].x[inds]
        paths[r].y = paths[r].y[inds]
        paths[r].nodes = paths[r].nodes[inds]
        # paths[r].times = paths[r].times[inds]
        paths[r].actions = paths[r].actions[inds]
        paths[r].headings_rad = paths[r].headings_rad[inds]

    return paths


def robot_path(model, path_strategy="", path_unit=0.5):

    # model
    settings = Config()
    model = CreateDstarLiteModel(settings)
    model_i = deepcopy(model)

    # # mrpp dstar lite
    # [paths, iters_proc_time] = main(model)
    mrpp_obj = MRPP(model)

    paths = mrpp_obj.paths
    robot_count = model.robot_count

    # modify paths
    paths = modify_path(paths)
    # paths = remove_wait(paths)

    if not path_strategy == "summery":
        for p in paths:
            p.x = p.x * path_unit
            p.y = p.y * path_unit

    else:
        # summerize paths
        for r, p in enumerate(paths):
            inds = []
            k = -1
            length = len(p.nodes)
            while k < length-2:
                k += 1
                inds.append(k)
                while p.dirs[k] == p.dirs[k+1] and k < length-2 or p.nodes[k] == p.nodes[k+1]:
                    k += 1

            inds.append(length-1)
            inds2 = np.array(inds)
            paths[r].nodes = paths[r].nodes[inds2]
            paths[r].headings_rad = paths[r].headings_rad[inds2]
            paths[r].x = paths[r].x[inds2] * path_unit
            paths[r].y = paths[r].y[inds2] * path_unit

    return [paths, robot_count]


if __name__ == '__main__':
    pass
    path_unit = 0.5
    path_strategy = ""  # summery
    [paths, robot_count] = robot_path(path_strategy, path_unit)

    # print(paths[1].headings_rad)
    print(paths[0].nodes)
    print(paths[0].actions)
    # print(paths[0].times)
    # print(paths[1].x)
    # print(paths[1].y)
