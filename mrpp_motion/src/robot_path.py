#! /usr/bin/env python3
import numpy as np
from mrpp_dsl.main import main


def robot_path(model, path_strategy="", path_unit=0.5):

    # path coords, nodes, directionsby main
    [paths, times, robot_count] = main(model)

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
            length = len(p.dirs)
            while k < length-2:
                k += 1
                inds.append(k)
                while p.dirs[k] == p.dirs[k+1] and k < length-2:
                    k += 1

            inds.append(length-1)
            inds2 = np.array(inds)
            paths[r].nodes = paths[r].nodes[inds2]
            paths[r].dirs = paths[r].dirs[inds2]
            paths[r].x = paths[r].x[inds2] * path_unit
            paths[r].y = paths[r].y[inds2] * path_unit

    # for r in range(robot_count):
    #     print(" ======== " + str(r+1))
    #     print('    x', paths[r].x)
    #     print('nodes', paths[r].nodes)
    #     print(' dirs', paths[r].dirs)
    #     print('lengs', paths[r].lengs)

    return [paths, robot_count]


if __name__ == '__main__':
    from mrpp_dsl.create_mrdsl_model import CreateDstarLiteModel
    model = CreateDstarLiteModel()
    path_unit = 0.5
    path_strategy = ""  # summery
    [paths, robot_count] = robot_path(model, path_strategy, path_unit)
    print(paths[0].x)
    print(paths[0].y)
    print(paths[0].dirs)
    print(paths[0].headings_rad)
    print(paths[0].actions)
