import numpy as np


def node_to_dir(x, y):
    dirs = []
    for i in range(1, len(x)):
        x1 = x[i-1]
        y1 = y[i-1]
        x2 = x[i]
        y2 = y[i]

        dy = y2-y1
        dx = x2-x1
        theta = np.arctan2(dy, dx)
        dirs.append(np.rad2deg(theta))

    dirs.append(dirs[-1])
    return np.array(dirs)
