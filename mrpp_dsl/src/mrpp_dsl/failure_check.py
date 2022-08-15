
def failure_check(robots, robot_list, t):
    is_failed = False
    if t < 3 or robot_list == []:
        return is_failed

    stop_count = 0
    for r in robot_list:
        if robots[r].path[-1] == robots[r].path[-2]:
            stop_count += 1

    if stop_count == len(robot_list):
        is_failed = True

    return is_failed
