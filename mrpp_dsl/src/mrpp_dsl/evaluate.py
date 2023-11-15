import os
import csv
import numpy as np
from mrpp_dsl.utils import distance


# if there is a turn after wait: first turn then wait
def reorder(headings, actions):
    for i in range(1, len(actions)-1):
        if actions[i] == 'wait' and actions[i+1] == 'turn':
            actions[i] = "turn"
            actions[i+1] = "wait"
            headings[i] = headings[i+1]
    return headings, actions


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


def node_to_lengs(x, y, dist_type):
    lengs = []
    for i in range(1, len(x)):
        d = distance(x[i-1], y[i-1], x[i], y[i], dist_type)
        lengs.append(d)
    return np.array(lengs)


def cal_total_len(x, y):

    dxPath = np.diff(x)
    dyPath = np.diff(y)
    dxPath2 = np.power(dxPath, 2)
    dyPath2 = np.power(dyPath, 2)

    # path length
    path_length = sum(np.sqrt(np.add(dxPath2, dyPath2)))

    return path_length


def cal_smoothness(nodes, dirs):

    dn = np.diff(nodes)
    dirs1 = np.array(dirs)
    dirs1 = np.deg2rad(dirs1)
    dirs2 = dirs1[np.where(dn != 0)]
    d_theta = [np.arctan2(np.sin(dirs2[i]-dirs2[i-1]),
                          np.cos(dirs2[i]-dirs2[i-1])) for i in range(1, len(dirs2))]
    d_theta = sum(np.abs(d_theta))
    smoothness = np.rad2deg(d_theta)

    return smoothness


def collision_check(paths):

    robot_count = len(paths)
    pl = [len(p.nodes) for p in paths]
    pl = np.array(pl)
    inds = np.argsort(pl)
    inds = inds[-1::-1]

    # collision check
    flag = False
    print("\n---- collision check ----")
    for i in range(robot_count-1):
        for j in range(i+1, robot_count):
            jl = pl[inds[j]]
            il = pl[inds[i]]
            for k in range(il):
                if k <= jl-1:
                    if paths[inds[i]].nodes[k] == paths[inds[j]].nodes[k]:
                        flag = 1
                        print("collision type 1, robot",
                              inds[i], "and ", inds[j], "in", k)

                    if k < il - 1 and k < jl - 1 and (paths[inds[i]].nodes[k] == paths[inds[j]].nodes[k + 1]) and (
                            paths[inds[i]].nodes[k + 1] == paths[inds[j]].nodes[k]):
                        flag = 1
                        print("collision type 2, robot",
                              inds[i], "and ", inds[j], "in", k)
                if k >= jl:
                    if paths[inds[i]].nodes[k] == paths[inds[j]].nodes[jl-1]:
                        flag = 1
                        print("collision type 3, robot",
                              inds[i], "and ", inds[j], "in", k)
    if not flag:
        print(" No Collision!")
        return False
    else:
        return True


class Path(object):
    def __init__(self, model, robot):
        # # path summery
        # nodes = np.array(robot.path)
        # inds = np.where(np.diff(nodes) != 0)
        # inds = np.append(inds, len(nodes)-1)
        # self.nodes = nodes[inds]

        # headings: for robots control
        # dirs: for calculating smoothness

        robot.dirs.pop(0)
        robot.dirs.append(robot.dirs[-1])
        headings = np.rad2deg(robot.dirs)
        actions = np.array(robot.actions)
        self.nodes = np.array(robot.path)
        self.steps_n = len(self.nodes)

        # self.headings, self.actions = headings, actions
        [self.headings, self.actions] = reorder(headings, actions)
        self.headings_rad = np.deg2rad(self.headings)
        self.makespan = len(self.actions)-1

        self.x = np.array([model.nodes.x[i] for i in self.nodes])
        self.y = np.array([model.nodes.y[i] for i in self.nodes])
        self.length = cal_total_len(self.x, self.y)

        # degree for smoothness calculations
        self.dirs = node_to_dir(self.x, self.y)
        # self.lengs = node_to_lengs(self.x, self.y, model.dist_type)
        self.smoothness = round(cal_smoothness(self.nodes, self.dirs), 1)
        self.turns = round(self.smoothness/90, 1)

        self.times = np.array(robot.times)


class Evaluate:
    def __init__(self, mrpp_obj, settings, model):

        self.model = model
        self.paths = mrpp_obj.paths
        self.succeeded = True
        self.is_col = False
        self.coll_list = []
        self.makespan = 0
        self.max_steps = 0
        self.total_steps = 0
        self.total_turns = 0
        self.total_angles = 0
        self.total_length = 0
        self.total_smoothness = 0
        self. max_time = 0
        self.proc_time = mrpp_obj.proc_time

        self.n_expanded_1 = mrpp_obj.t
        self.n_expanded_2 = mrpp_obj.mean_iters_proc_time
        self.n_expanded_3 = 0
        self.n_unique = 0
        self.n_opened = 0
        self.n_reopened = 0
        self.n_final_open = 0
        self.n_closed = 0

        for p in self.paths:
            self.total_length += p.length
            self.total_angles += p.smoothness
            self.total_smoothness += p.smoothness
            self.total_turns += p.turns
            self.makespan = max(self.makespan, p.makespan)
            self.max_steps = max(self.max_steps, p.steps_n)
            self.max_time = max(self. max_time, p.times[-1])
            self.total_steps += p.steps_n

        # collision check
        self.is_col = collision_check(self.paths)
        if self.is_col:
            self.succeeded = False

        # record results
        self.record(settings)

    def record(self, settings):

        self.fields = ["id", "method", "succ", "nr", "max_indep", "max_steps", "total_steps", "proc_time",
                       "n_expanded_1", "n_expanded_2", "n_expanded_3", "n_unique", "n_opened", "n_reopened",
                       "n_final_open", "n_closed"]

        if settings.simple_case:
            csv_path = os.path.join(settings.simple_save_path, settings.simple_save_name)
        else:
            save_base_path = os.path.join(settings.save_path, settings.model_folder_name)
            csv_path = os.path.join(save_base_path, "n_"+str(settings.nr)) + ".csv"

        with open(csv_path, 'a', newline='') as file:
            writer = csv.writer(file)
            # writer.writerow(self.fields)
            writer.writerow([settings.id, settings.method,
                             self.succeeded, self.model.robot_count, 0, self.max_steps, self.total_steps,
                             self.proc_time, self.n_expanded_1, self.n_expanded_2, self.n_expanded_3, self.n_unique,
                             self.n_opened, self.n_reopened, self.n_final_open, self.n_closed])


def init_record(settings):

    fields = ["id", "method", "succ", "nr", "max_indep", "max_steps", "total_steps", "proc_time",
              "n_expanded_1", "n_expanded_2", "n_expanded_3", "n_unique", "n_opened", "n_reopened",
              "n_final_open", "n_closed"]

    save_base_path = os.path.join(settings.save_path, settings.model_folder_name)
    csv_path = os.path.join(save_base_path, "n_"+str(settings.nr)) + ".csv"
    with open(csv_path, 'w+', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(fields)
        writer.writerow([settings.id, settings.method])
