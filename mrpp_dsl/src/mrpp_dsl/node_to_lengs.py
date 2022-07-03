import numpy as np
from mrpp_dsl.distance import distance


def node_to_lengs(x, y, dist_type):
    lengs = []
    for i in range(1, len(x)):
        d = distance(x[i-1], y[i-1], x[i], y[i], dist_type)
        lengs.append(d)
    return np.array(lengs)
