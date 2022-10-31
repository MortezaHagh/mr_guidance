# pyright: reportMissingImports=false

import numpy as np
from create_model import CreateModel


class CreateDstarLiteModel(CreateModel):
    def __init__(self, setting):
        map_id = setting.map_id
        CreateModel.__init__(self, map_id)

        print('Create DstarLite Model from Base Model')

        if setting.adj_type == '4adj':
            ixy = [[1, 0], [0, 1], [0, -1], [-1, 0]]
            nAdj = 4
        elif setting.adj_type == '8adj':
            ixy = [[1, 0], [0, 1], [0, -1], [-1, 0],
                   [1, 1], [-1, -1], [-1, 1], [1, -1]]
            nAdj = 8

        if setting.dist_type == 'manhattan':
            edge_len = 2
        elif setting.dist_type == 'euclidean':
            edge_len = np.sqrt(2)

        self.robot_count = 0
        self.gv_srv_name = "/update_GV"
        self.res_len = setting.res_len
        self.pred_len = setting.pred_len
        self.adj_type = setting.adj_type
        self.path_unit = setting.path_unit
        self.edge_time = setting.edge_time
        self.dist_type = setting.dist_type
        self.dist_type2 = setting.dist_type2
        self.expand_method = setting.expand_method

        # successors and predecessors, GV
        GV = [0 for i in range(self.nodes.count)]
        GVcolor = [0 for i in range(self.nodes.count)]
        successors = [np.array([], dtype='int') for i in range(self.nodes.count)]
        succ_cost = [np.array([]) for i in range(self.nodes.count)]
        predecessors = [np.array([], dtype='int') for i in range(self.nodes.count)]
        pred_cost = [np.array([]) for i in range(self.nodes.count)]

        for inode in range(self.nodes.count):
            if not inode in self.obst.nodes:
                xnode = self.nodes.x[inode]
                ynode = self.nodes.y[inode]

                for iadj in range(nAdj):
                    ix = ixy[iadj][0]
                    iy = ixy[iadj][1]
                    newx = xnode+ix
                    newy = ynode+iy

                    # check if the Node is within array bound
                    if (self.map.x_min <= newx <= self.map.x_max) and (self.map.y_min <= newy <= self.map.y_max):
                        new_node = inode+ix+iy*(self.map.nx)

                        if not new_node in self.obst.nodes:
                            successors[inode] = np.append(
                                successors[inode], new_node)
                            predecessors[new_node] = np.append(
                                predecessors[new_node], inode)

                            if ix != 0 and iy != 0:
                                cost = edge_len
                            else:
                                cost = 1

                            succ_cost[inode] = np.append(
                                succ_cost[inode], cost)
                            pred_cost[new_node] = np.append(
                                pred_cost[new_node], cost)
            else:
                GV[inode] = -1

        self.successors = successors
        self.succ_cost = succ_cost
        self.predecessors = predecessors
        self.pred_cost = pred_cost
        self.GV = GV
        self.GVcolor = GVcolor


# if __name__ == '__main__':
#     import matplotlib.pyplot as plt
#     from plot_model import plot_model
#     from mr_settings import Settings
#     setting = Settings()
#     model = CreateDstarLiteModel(setting)
#     plot_model(model, [])
#     plt.show()