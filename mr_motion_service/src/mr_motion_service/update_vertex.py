# pyright: reportMissingImports=false

import numpy as np
from mr_utils import TopNode
from mrpp_dsl.distance import distance


def update_vertex(gv, robot, model, update_list):
    for node in update_list:
        if node != robot.goal_node:
            if gv.GV[node] in [0, robot.id]:
                succ = model.successors[node]
                succ_ind = [i for i, n in enumerate(succ) if gv.GV[n] in [0, robot.id]]
                if not succ_ind == []:
                    succ_ind = np.array(succ_ind)
                    succ_c = np.array(model.succ_cost[node])
                    succ_c = succ_c[succ_ind]
                    succ_g = np.array(robot.G[succ])
                    succ_g = succ_g[succ_ind]
                    robot.RHS[node] = min(succ_g+succ_c)
                else:
                    robot.RHS[node] = np.inf
            else:
                robot.RHS[node] = np.inf
        # else:
        #     gv.GV[node] = 0


        open_nodes = [op.node for op in robot.open.list]
        if node in open_nodes:
            ind = open_nodes.index(node)
            robot.open.list.pop(ind)
            robot.open.count -= 1

        if robot.G[node] != robot.RHS[node]:
            robot.open.count += 1
            op = TopNode(robot, model.dist_type2)
            op.node = node
            x = model.nodes.x[node]
            y = model.nodes.y[node]
            sx = model.nodes.x[robot.start['node']]
            sy = model.nodes.y[robot.start['node']]
            op.h_cost = distance(sx, sy, x, y, model.dist_type2)
            c = min(robot.G[node], robot.RHS[node])
            op.key = [c+robot.km+op.h_cost, c]
            op.ind = robot.open.count
            robot.open.list.append(op)
