#! /usr/bin/env python3
import numpy as np
from mrpp_dsl.main_time import main  # main_time, main, main_0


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
        paths[r].times = paths[r].times[inds]
        paths[r].actions = paths[r].actions[inds]
        paths[r].headings_rad = paths[r].headings_rad[inds]

    return paths


def robot_path(model, path_strategy="", path_unit=0.5):

    # path coords, nodes, directionsby main
    [paths, times, robot_count] = main(model)

    # modify paths
    paths = modify_path(paths)
    # paths = remove_wait(paths)

    if not path_strategy == "summery":
        # return main path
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
    from mrpp_dsl.create_mrdsl_model import CreateDstarLiteModel
    setting = {'adj_type': '4adj', 'dist_type': 'manhattan', 'dist_type2': 'manhattan',
               'expand_method': 'heading', 'res_len': 4, 'pred_len': 1000, 'edge_time': 6, 'map_id': 4}
    model = CreateDstarLiteModel(setting)
    path_unit = 0.5
    path_strategy = ""  # summery
    [paths, robot_count] = robot_path(model, path_strategy, path_unit)
    print('------------\n', 'paths are ready\n', '------------')

    # print(paths[1].headings_rad)
    print(paths[0].actions)
    print(paths[0].times)
    # print(paths[1].nodes)
    # print(paths[1].x)
    # print(paths[1].y)
