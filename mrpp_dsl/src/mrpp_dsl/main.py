import time
from mrpp_dsl.final_path import Path
from mrpp_dsl.initialize import initialize
from mrpp_dsl.update_map import update_map
from mrpp_dsl.cal_priority import cal_priority
from mrpp_dsl.failure_check import failure_check
# adapted_dstarlite, adapted_dstarlite_2
from mrpp_dsl.adapted_dstarlite_2 import adapted_dstarlite
from mrpp_dsl.modify_action_times import modify_action_times


def main(model):

    [open, robots, update_list] = initialize(model)

    t = 1  # for environment change
    k = 0  # for failure check
    run_times = []  # run time of each iteration
    ac_time = 0.00  # action times at the end of each iteration
    robot_list = [i for i in range(model.robot_count)]
    is_complete = [0 for i in range(model.robot_count)]

    # # multirobot D*Lite PP
    while False in is_complete:

        # prioritize_robot_list
        priority_list = cal_priority(model, robots, robot_list)

        # process time
        t_start = time.process_time()

        # adapted MR DstarLite
        for r in priority_list:
            [model, open[r], robots[r], is_complete[r], update_list, ac_time] = adapted_dstarlite(
                model, open[r], robots[r], is_complete[r], update_list, ac_time)

            # update Robot list
            if is_complete[r] == 2:
                robot_list.remove(r)

        # time
        run_times.append(round(time.process_time()-t_start, 3))

        # modify action times
        robots = modify_action_times(robots)

        # failure check
        t = t+1
        is_failed = failure_check(robots, robot_list, t)
        if is_failed == True:
            if k == 4:
                print("\n**** failed in path planning for all robots ****")
                break
            else:
                k += 1
        else:
            k = 0

        # # update data based on the environmental changes
        # [model, update_list] = update_map(model, update_list, t)

    # path data
    paths = []
    for robot in robots:
        paths.append(Path(model, robot))

    return paths, run_times, model.robot_count
