import numpy as np


def modify_action_times(robots):
    ac_times = [r.times[-1] for r in robots if r.actions[-1] != 'wait']
    ac_times = np.array(ac_times)
    min_time = np.min(ac_times)

    for r in robots:
        if r.actions[-1] == 'wait':
            r.times[-1] = round(min_time, 2)

    return robots
