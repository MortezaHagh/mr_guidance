# pyright: reportMissingImports=false

import numpy as np
from update_vertex import update_vertex


def top_key(open):

    keys = np.array([[np.random.rand(1)[-1], op.key[1], op.key[0]] for op in open.list])
    ind = np.lexsort(keys.T)
    top_node = open.list[ind[0]]
    top_node.ind = ind[0]

    return top_node


def compare_keys(key1, key2):
    result = True
    if key1[0] > key2[0]:
        result = False
    elif key1[0] == key2[0]:
        if key1[1] >= key2[1]:
            result = False
    return result


def compute_shortest_path(gv, robot, model):

    csp_flag = True

    # start
    start = robot.start

    # select top key
    top_node = top_key(robot.open)

    # update start_key
    c = min(robot.G[start['node']], robot.RHS[start['node']])
    start['key'] = [c+robot.km, c]

    while compare_keys(top_node.key, start['key']) or robot.RHS[start['node']] != robot.G[start['node']]:
        csp_flag = True
        k_old = top_node.key
        k_new = min(robot.G[top_node.node], robot.RHS[top_node.node]) + \
            np.array([top_node.h_cost+robot.km, 0])

        # remove topkey from open
        robot.open.list.pop(top_node.ind)
        robot.open.count = robot.open.count - 1

        # update vertex
        update_list = model.predecessors[top_node.node]
        if compare_keys(k_old, k_new):
            robot.open.list.append(top_node)
            robot.open.list[-1].key = k_new
            robot.open.count += 1
        else:
            if robot.G[top_node.node] > robot.RHS[top_node.node]:
                robot.G[top_node.node] = robot.RHS[top_node.node]
            else:
                robot.G[top_node.node] = np.inf
                update_list = np.append(update_list, top_node.node)
            update_vertex(gv, robot, model, update_list)

        #
        if top_node.node == robot.start['node'] and robot.RHS[robot.start['node']] == np.inf:
            csp_flag = False
            # print("csp_flag = False")
            break
        #
        if robot.open.list == []:
            # print("open.list == []")
            break

        # select top key
        try:
            top_node = top_key(robot.open)
        except:
            csp_flag = False
            break

        # update start_key
        c = min(robot.G[start['node']], robot.RHS[start['node']])
        start['key'] = [c+robot.km, c]

    if robot.RHS[robot.start['node']] == np.inf:
        csp_flag = False

    robot.csp_flag = csp_flag
