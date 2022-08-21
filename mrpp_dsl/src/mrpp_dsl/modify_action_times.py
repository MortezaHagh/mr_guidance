import numpy as np


def modify_action_times(robots):
    ac_times = [r.times[-1] for r in robots if r.actions[-1] != 'wait']
    if len(ac_times) == 0:
        return robots

    ac_times = np.array(ac_times)
    sort_time = np.sort(ac_times)

    new_time = sort_time[-1]  # policy min or max

    for r in robots:
        if r.actions[-1] == 'wait':
            r.times[-1] = round(new_time, 2)

    return robots
