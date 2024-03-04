import numpy as np
from mrpp_dsl.utils import TopNode
from mrpp_dsl.utils import distance


def update_vertex(open, robot, model, update_list):
    for node in update_list:
        if node != robot.goal_node:
            if model.GV[node] in [0, robot.id]:
                succ = model.successors[node]
                succ_ind = [i for i, n in enumerate(succ) if model.GV[n] in [0, robot.id]]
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

        open_nodes = [op.node for op in open.list]
        if node in open_nodes:
            ind = open_nodes.index(node)
            open.list.pop(ind)
            open.count -= 1

        if robot.G[node] != robot.RHS[node]:
            open.count += 1
            op = TopNode()
            op.node = node
            x = model.nodes.x[node]
            y = model.nodes.y[node]
            sx = model.nodes.x[robot.start['node']]
            sy = model.nodes.y[robot.start['node']]
            op.h_cost = distance(sx, sy, x, y, model.dist_type2)
            c = min(robot.G[node], robot.RHS[node])
            op.key = [c+robot.km+op.h_cost, c]
            op.ind = open.count
            open.list.append(op)

    return open, robot


def update_map(model, update_list, t):

    if t == 2:
        new_obst_node = 31
        model.GV[new_obst_node] = -1

        for ind, node in enumerate(model.predecessors[new_obst_node]):
            model.pred_cost[new_obst_node][ind] = np.inf
            suc_ind = np.where(model.successors[node] == new_obst_node)
            model.succ_cost[node][suc_ind] = np.inf

        update_list[-1] = model.predecessors[new_obst_node]

    return model, update_list
