import numpy as np
from mrpp_dsl.create_model import CreateModel


class CreateDstarLiteModel(CreateModel):
    def __init__(self, settings):
        CreateModel.__init__(self, settings)

        print('Create DstarLite Model from Base Model')

        # settings
        if settings.adj_type == '4adj':
            ixy = [[1, 0], [0, 1], [0, -1], [-1, 0]]
            nAdj = 4
        elif settings.adj_type == '8adj':
            ixy = [[1, 0], [0, 1], [0, -1], [-1, 0],
                   [1, 1], [-1, -1], [-1, 1], [1, -1]]
            nAdj = 8

        if settings.dist_type == 'manhattan':
            edge_len = 2
        elif settings.dist_type == 'euclidean':
            edge_len = np.sqrt(2)

        self.res_len = settings.res_len
        self.pred_len = settings.pred_len
        self.adj_type = settings.adj_type
        self.pred_len_t = settings.pred_len_t
        self.edge_time = settings.edge_time
        self.dist_type = settings.dist_type
        self.dist_type2 = settings.dist_type2
        self.expand_method = settings.expand_method

        # for mr_motion_service
        self.gv_srv_name = "/update_GV" 
        self.path_unit = settings.path_unit

        # successors and predecessors, GV
        GV = np.zeros(self.nodes.count)
        GVT = [{} for i in range(self.nodes.count)]
        GVcolor = np.zeros(self.nodes.count) # for mr_motion_service
        successors = [np.array([], dtype='int') for i in range(self.nodes.count)]
        succ_cost = [np.array([]) for i in range(self.nodes.count)]
        predecessors = [np.array([], dtype='int') for i in range(self.nodes.count)]
        pred_cost = [np.array([]) for i in range(self.nodes.count)]

        for inode in range(self.nodes.count):
            if not inode in self.obsts.nodes:
                xnode = self.nodes.x[inode]
                ynode = self.nodes.y[inode]

                for iadj in range(nAdj):
                    ix = ixy[iadj][0]
                    iy = ixy[iadj][1]
                    newx = xnode+ix
                    newy = ynode+iy

                    # check if the Node is within array bound
                    if (self.map.x_min <= newx <= self.map.x_max) and (self.map.y_min <= newy <= self.map.y_max):
                        new_node = inode+(ix)+(iy)*(self.map.nx)

                        if not new_node in self.obsts.nodes:
                            successors[inode] = np.append(successors[inode], new_node)
                            predecessors[new_node] = np.append(predecessors[new_node], inode)

                            if ix != 0 and iy != 0:
                                cost = edge_len
                            else:
                                cost = 1

                            succ_cost[inode] = np.append(succ_cost[inode], cost)
                            pred_cost[new_node] = np.append(pred_cost[new_node], cost)
            else:
                GV[inode] = -1
                GVT[inode][-1] = -1

        #
        self.successors = successors
        self.succ_cost = succ_cost
        self.predecessors = predecessors
        self.pred_cost = pred_cost
        self.GV = GV
        self.GVT = GVT
        self.GVcolor = GVcolor


if __name__ == '__main__':
    from config import Config
    import matplotlib.pyplot as plt
    from mrpp_dsl.plotter import Plotter
    settings = Config()
    settings.map_id = 4
    model = CreateDstarLiteModel(settings)
    plotter = Plotter(model)
    plt.show()
