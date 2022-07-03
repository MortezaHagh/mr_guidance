import numpy as np
from mrpp_dsl.distance import distance
from mrpp_dsl.update_vertex import update_vertex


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
