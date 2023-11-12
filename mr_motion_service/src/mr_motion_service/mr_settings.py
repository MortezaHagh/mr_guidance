#! /usr/bin/env python

# dist_type: manhattan or euclidean
# expand_method: random or heading

class Settings(object):
    def __init__(self):
        self.map_id = 1
        self.adj_type = '4adj'
        self.dist_type = 'manhattan'
        self.dist_type2 = 'manhattan'
        self.expand_method = 'heading'
        self.res_len = 4
        self.pred_len = 100
        self.edge_time = 6
        self.path_unit = 0.5


# 'adj_type': '4adj'
# 'dist_type': 'manhattan'
# 'dist_type2': 'manhattan'
# 'expand_method': 'heading'
# 'res_len': 4
# 'pred_len': 1000
# 'edge_time': 6
# 'map_id': 4