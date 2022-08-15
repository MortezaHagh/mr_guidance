import numpy as np


def modify_action_times(robots):
    dac_times = [r.times[-1]-r.times[-2]
                 for r in robots if r.actions[-1] != 'wait']
    dac_times = np.array(dac_times)
    min_dtime = np.min(dac_times)

    for r in robots:
        if r.actions[-1] == 'wait':
            r.times[-1] = round(r.times[-1]+min_dtime, 2)

    return robots
