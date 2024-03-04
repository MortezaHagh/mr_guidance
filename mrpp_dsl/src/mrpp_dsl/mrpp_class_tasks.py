import time
import numpy as np
from copy import deepcopy
from mrpp_dsl.plotter import Plotter
from mrpp_dsl.evaluate import Path
from mrpp_dsl.utils import distance
from mrpp_dsl.utils import TopNode, Open


class MRPP:
    def __init__(self, model):

        self.model = model
        self.GV = self.model.GV
        self.GVT = self.model.GVT
        del self.model.GV
        del self.model.GVT
        self.initialize()
        self.main()

    def initialize(self):
        self.do_plot = True
        self.success = False
        self.open = []
        self.paths = []
        self.robots = []
        self.update_list = []
        self.iters_proc_time = []
        self.current_nodes = []
        self.end_time = None
        self.start_time = None
        self.proc_times = None
        self.mean_iters_proc_time = None
        for robot in self.model.robots:
            self.GV[robot.start_node] = robot.id
            self.GVT[robot.start_node][robot.id-1] = 0
            self.robots.append(deepcopy(robot))
            self.update_list.append(set())
            # open
            top_node = TopNode()
            top_node.node = robot.goal_node
            top_node.h_cost = distance(robot.xs, robot.ys, robot.xt, robot.yt, self.model.dist_type2)
            top_node.key = [top_node.h_cost+0, 0]
            top_node.ind = 0
            self.open.append(Open(top_node))
            self.current_nodes.append(robot.start_node)

        # environment changes
        self.update_list.append(set())

        self.goal_i = 0
        self.t = 0  # for environment change
        self.k = 0  # for failure check
        self.iters_proc_time = []  # run time of each iteration
        self.ac_time = 0.00  # action times at the end of each iteration
        self.is_complete = [0 for i in range(self.model.robot_count)]
        self.robots_env_v = list(range(self.model.robot_count+1))

        # plot
        if self.do_plot:
            self.plotter = Plotter(self.model)
            self.plotter.update1(self.current_nodes)
        del self.model.robots

    def main(self):

        self.all_csp_flags = True
        self.success = True
        self.start_time = time.process_time()
        robot_list = np.array([i for i in range(self.model.robot_count)])

        # # multirobot D*Lite PP
        while 0 in self.is_complete:

            #
            self.all_csp_flags = True

            # prioritize_robot_list
            priority_list = self.cal_priority(robot_list)
            # priority_list = cal_priority_time(model, robots, robot_list)

            # loop process time
            iter_t_start = time.process_time()

            # adapted MR DstarLite
            for r in priority_list:

                # check start time
                # if self.robots[r].ts > self.t:
                #     continue

                # ============================================================
                self.adapted_dstarlite(r)
                self.current_nodes[r] = self.robots[r].path[-1]
                # ============================================================

                # update Robot list
                # assign new task
                if self.is_complete[r] == 2:
                    if len(self.model.goals) > 0:
                        self.set_new_goal(r)
                        self.is_complete[r] = 0
                    else:
                        robot_list = np.delete(robot_list, np.where(robot_list == r))

                if self.do_plot:
                    # self.plotter.update2(self.current_nodes)
                    self.plotter.update3(self.robots, self.t)

            # loop run time
            self.iters_proc_time.append(round(time.process_time()-iter_t_start, 4))
            self.t = self.t+1
            # print("t:", self.t)

            # # modify action times
            # self.modify_action_times()

            # if all robots find path
            # if self.all_csp_flags:
            #     for r in priority_list:
            #         self.robots[r].path.extend(self.robots[r].pred_path)
            #     break

            # failure check
            is_failed = self.failure_check(priority_list)
            if is_failed:
                print(" failed ==================")
                self.success = False
                break

            # # update data based on the environmental changes
            # [model, update_list] = update_map(model, update_list, t)

        # end - path data
        self.end_time = time.process_time()
        self.proc_time = round((self.end_time - self.start_time), 4)
        self.mean_iters_proc_time = round(sum(self.iters_proc_time)/self.t, 4)
        for robot in self.robots:
            self.paths.append(Path(self.model, robot))

    def set_new_goal(self, r_ind):
        self.goal_i += 1
        self.robots[r_ind].goal_i += 1
        print("goal_i", self.goal_i)
        new_goal = self.model.goals.pop(0)
        self.robots[r_ind].xs = self.robots[r_ind].xt
        self.robots[r_ind].ys = self.robots[r_ind].yt
        self.robots[r_ind].xt = new_goal.x
        self.robots[r_ind].yt = new_goal.y
        self.robots[r_ind].ts = self.t
        self.robots[r_ind].heading = np.deg2rad(0)
        self.robots[r_ind].start_node = self.robots[r_ind].goal_node
        self.robots[r_ind].goal_node = new_goal.node

        self.robots[r_ind].km = 0
        self.robots[r_ind].csp_flag = True
        self.robots[r_ind].s_goal = new_goal.node
        self.robots[r_ind].s_last = self.robots[r_ind].start_node
        # self.robots[r_ind].path = [self.robots[r_ind].start_node]       # traversed path
        self.robots[r_ind].pred_path = [self.robots[r_ind].start_node]  # planned path
        self.robots[r_ind].pred_path_t = [self.robots[r_ind].start_node]  # planned path
        self.robots[r_ind].G = np.inf*np.ones(self.model.nodes.count)
        self.robots[r_ind].RHS = np.inf*np.ones(self.model.nodes.count)
        self.robots[r_ind].RHS[self.robots[r_ind].goal_node] = 0
        self.robots[r_ind].start = {'node': self.robots[r_ind].start_node, 'key': np.inf*np.ones(2)}
        self.robots[r_ind].times = [0]
        self.robots[r_ind].actions = ['wait']
        self.robots[r_ind].dirs = [self.robots[r_ind].heading]
        self.robots[r_ind].res_path = [self.robots[r_ind].start_node]  # reserved path for traverse

        self.GV[self.robots[r_ind].start_node] = self.robots[r_ind].id
        self.GVT[self.robots[r_ind].start_node][self.robots[r_ind].id-1] = self.t+1
        # open
        top_node = TopNode()
        top_node.node = self.robots[r_ind].goal_node
        top_node.h_cost = distance(self.robots[r_ind].xs, self.robots[r_ind].ys,
                                   self.robots[r_ind].xt, self.robots[r_ind].yt, self.model.dist_type2)
        top_node.key = [top_node.h_cost+0, 0]
        top_node.ind = 0
        self.open[r_ind] = Open(top_node)

        self.plotter.add_goal(new_goal, r_ind, self.robots[r_ind].goal_i)

    def cal_priority(self, robot_list):
        '''calculate robots priority based on distance'''
        robot_list_ = []
        for r in robot_list:
            if self.robots[r].ts >= self.t:
                self.robots[r].path.append(self.robots[r].path[-1])
            else:
                robot_list_.append(r)
        # robot_list_ = [r for r in robot_list if self.robots[r].ts < self.t]
        priority_list = []
        dists = np.array([])
        for i in robot_list_:
            current_node = self.robots[i].path[-1]
            x = self.model.nodes.x[current_node]
            y = self.model.nodes.y[current_node]
            d = distance(x, y, self.robots[i].xt, self.robots[i].yt, self.model.dist_type)
            dists = np.append(dists, d)
        inds = np.argsort(dists)
        priority_list = robot_list[inds]
        return priority_list

    def cal_priority_time(self, robot_list):
        priority_list = []
        dists = np.array([])
        for i in robot_list:
            current_node = self.robots[i].path[-1]
            x = self.model.nodes.x[current_node]
            y = self.model.nodes.y[current_node]
            d = distance(x, y, self.robots[i].xt, self.robots[i].yt, self.model.dist_type)
            dists = np.append(dists, d)

        times = [self.robots[i].times[-1] for i in robot_list]
        times = np.array(times)
        m = [dists, times]
        inds = np.lexsort(m)
        priority_list = robot_list[inds]
        return priority_list

    def modify_action_times(self):
        ac_times = [r.times[-1] for r in self.robots if r.actions[-1] != 'wait']
        if len(ac_times) == 0:
            return

        ac_times = np.array(ac_times)
        sort_time = np.sort(ac_times)
        new_time = sort_time[-1]  # policy min or max
        for r in self.robots:
            if r.actions[-1] == 'wait':
                r.times[-1] = round(new_time, 2)

    def failure_check(self, robot_list):
        is_failed = False
        if self.t < 3 or len(robot_list) == 0:
            self.k = 0
            return False

        stop_count = 0
        for r in robot_list:
            if self.robots[r].path[-1] == self.robots[r].path[-2]:
                stop_count += 1

        if stop_count == len(robot_list):
            is_failed = True
            if self.k == 4:
                return True
                # raise ("\n**** failed in path planning for all robots ****")
            else:
                self.k += 1

        if is_failed:
            self.k += 1
        else:
            self.k = 0

        return False

    # =================================================================================================
    # =================================================================================================
    # =================================================================================================

    def action_time(self, ind=None, dtheta=0, k=0):
        t0 = self.robots[ind].times[-1]
        if self.robots[ind].actions[-1] == "wait":
            t = self.robots[ind].times[-1]

        if k == 0:
            if self.robots[ind].actions[-2] in ["turn", "wait"]:  # ***
                t = t0 + 2.75
            else:
                t = t0 + 2.5

        if k == 1:
            t = t0 + 1.74
            if dtheta > np.pi/2:
                t = t + 1.57
            self.robots[ind].times.append(round(t, 2))

            t = t + 2.75

        self.robots[ind].times.append(round(t, 2))

    def action_time_fix(self, r_ind=None, dtheta=0, k=0):
        t0 = self.robots[r_ind].times[-1]
        t = t0

        if k == 1:
            t = t0 + self.model.edge_time
            if dtheta > np.pi/2:
                t = t + self.model.edge_time
            self.robots[r_ind].times.append(round(t, 2))

        t = t + self.model.edge_time
        self.robots[r_ind].times.append(round(t, 4))

    def update_vertex(self, update_list, r_ind):
        for node in update_list:
            if node != self.robots[r_ind].goal_node:
                if self.GV[node] in [0, self.robots[r_ind].id]:
                    succ = self.model.successors[node]
                    succ_ind = [i for i, n in enumerate(succ)]
                    succ_ind = [i for i, n in enumerate(succ) if self.GV[n] in [0, self.robots[r_ind].id]]
                    if succ_ind:
                        succ_ind = np.array(succ_ind)
                        succ_c = np.array(self.model.succ_cost[node])
                        succ_c = succ_c[succ_ind]
                        succ_g = np.array(self.robots[r_ind].G[succ])
                        succ_g = succ_g[succ_ind]
                        self.robots[r_ind].RHS[node] = min(succ_g+succ_c)
                    else:
                        self.robots[r_ind].RHS[node] = np.inf
                else:
                    self.robots[r_ind].RHS[node] = np.inf

            if node in self.open[r_ind].nodes:
                ind = self.open[r_ind].nodes.index(node)
                self.open[r_ind].list.pop(ind)
                self.open[r_ind].count -= 1
                self.open[r_ind].nodes.pop(ind)

            if self.robots[r_ind].G[node] != self.robots[r_ind].RHS[node]:
                self.open[r_ind].count += 1
                op = TopNode()
                op.node = node
                x = self.model.nodes.x[node]
                y = self.model.nodes.y[node]
                sx = self.model.nodes.x[self.robots[r_ind].start['node']]
                sy = self.model.nodes.y[self.robots[r_ind].start['node']]
                op.h_cost = distance(sx, sy, x, y, self.model.dist_type2)
                c = min(self.robots[r_ind].G[node], self.robots[r_ind].RHS[node])
                op.key = [c+self.robots[r_ind].km+op.h_cost, c]
                op.ind = self.open[r_ind].count
                self.open[r_ind].list.append(op)
                self.open[r_ind].nodes.append(node)

    def update_map(self, update_list, t):

        if t == 2:
            new_obst_node = 31
            self.GV[new_obst_node] = -1

            for ind, node in enumerate(self.model.predecessors[new_obst_node]):
                self.model.pred_cost[new_obst_node][ind] = np.inf
                suc_ind = np.where(self.model.successors[node] == new_obst_node)
                self.model.succ_cost[node][suc_ind] = np.inf

            update_list[-1] = self.model.predecessors[new_obst_node]

    def update_data(self, nodes, r_ind):

        # update res_path
        # if self.GV[self.robots[r_ind].res_path[0]] == self.robots[r_ind].id:
        #     self.GV[self.robots[r_ind].res_path[0]] = 0
        deleted_res = self.robots[r_ind].res_path[0]
        self.robots[r_ind].res_path.pop(0)

        # for n in self.robots[r_ind].res_path:
        #     self.GV[n] = self.robots[r_ind].id

        # nodes to update for other robots
        update1 = set(nodes).symmetric_difference(set(self.robots[r_ind].pred_path))
        self.robots[r_ind].pred_path = nodes

        # # res_path
        # if not deleted_res in self.robots[r_ind].res_path:
        #     update1.add(deleted_res)

        # add predecessors
        neighbors = []
        for i in update1:
            neighbors.extend(self.model.predecessors[i])
        to_update = update1 | set(neighbors)
        self.update_list[self.robots[r_ind].id-1] = to_update

    def turn_cost(self, start_node, succ, current_dir):
        dtheta = []
        y = self.model.nodes.y[start_node]
        x = self.model.nodes.x[start_node]
        for i in succ:
            dy = self.model.nodes.y[i]-y
            dx = self.model.nodes.x[i]-x
            theta = np.arctan2(dy, dx)
            dt = np.arctan2(np.sin(theta-current_dir), np.cos(theta-current_dir))
            dtheta.append(dt)
        return dtheta

    def next_node(self, old_start_node, old_heading, r_ind, step=None):
        step_ = step + self.t
        succs = self.model.successors[old_start_node]

        # succs = [s for s in succs if s not in self.robots[r_ind].path]
        # if not succs:
        #     return None, None, None
        # succs = np.array(succs)

        # succ_inds = [i for i, n in enumerate(succs) if self.GV[n] in [0, self.robots[r_ind].id]]

        succ_inds = []
        for i, s in enumerate(succs):
            flag = True
            if s == self.robots[r_ind].path[-1]:
                continue
            for k, v in self.GVT[s].items():
                if (v == step_) or (v == -1):
                    flag = False
                    break
                if (v == step_-1):
                    if len(self.robots[k].pred_path_t) > (step-1):
                        if self.robots[k].pred_path_t[step-1] == old_start_node:
                            flag = False
                            break
            if flag:
                succ_inds.append(i)

        if not succ_inds:
            return None, None, None

        candids = succs[succ_inds]

        # new start node
        g_old_start = self.robots[r_ind].G[old_start_node]
        succ_c = self.model.succ_cost[old_start_node][succ_inds]
        succ_g = np.array(self.robots[r_ind].G[candids])

        costs = succ_c+succ_g

        # tiebreaking value
        dtheta = self.turn_cost(old_start_node, candids, old_heading)
        if self.model.expand_method == 'random':
            tie_breaker = np.random.rand(len(candids))
        elif self.model.expand_method == 'heading':
            tie_breaker = np.abs(dtheta)

        costss = [tie_breaker, costs]
        inds = np.lexsort(costss)

        # if (g_old_start+0) < costs[inds[0]]:
        #     return None, None, None

        dtheta = dtheta[inds[0]]
        new_heading = old_heading + dtheta
        new_start_node = candids[inds[0]]
        return new_start_node, new_heading, dtheta

    # =================================================================================================
    # =================================================================================================
    # =================================================================================================

    def adapted_dstarlite(self, r_ind):

        # update GV for pred_path
        for node in self.robots[r_ind].pred_path:
            if self.GV[node] == self.robots[r_ind].id:
                self.GV[node] = 0

        for node in self.robots[r_ind].pred_path_t:
            self.GVT[node].pop(r_ind, None)
        self.robots[r_ind].pred_path_t = []

        # update update_list after reaching the goal
        if self.is_complete[r_ind] == 1:
            if len(self.robots[r_ind].res_path) == 1:
                self.is_complete[r_ind] = 2
            nodes = [self.robots[r_ind].start['node']]
            self.GV[self.robots[r_ind].start['node']] = self.robots[r_ind].id
            self.GVT[self.robots[r_ind].start['node']][r_ind] = -1
            self.update_data(nodes, r_ind)
            return

        # update vertex
        to_update = set()
        v = [i for i in self.robots_env_v if i != (self.robots[r_ind].id-1)]
        for iv in v:
            to_update = to_update | self.update_list[iv]
        if to_update:
            self.update_vertex(to_update, r_ind)

        # compute shortest path
        if self.open[r_ind].list:
            self.compute_shortest_path(r_ind)

        # not successful
        old_start_node = self.robots[r_ind].start['node']
        old_heading = self.robots[r_ind].heading
        if not self.robots[r_ind].csp_flag:
            self.all_csp_flags = False
            self.robots[r_ind].actions.append('wait')
            nodes = [old_start_node]
            self.robots[r_ind].path.append(nodes[-1])
            self.robots[r_ind].dirs.append(old_heading)
            self.GV[nodes[-1]] = self.robots[r_ind].id
            self.GVT[nodes[-1]][r_ind] = self.t+1
            self.robots[r_ind].res_path.append(old_start_node)
            self.update_data(nodes, r_ind)
            return

        #
        step = 1
        new_start_node, new_heading, dtheta = self.next_node(old_start_node, old_heading, r_ind, step)

        # not successful
        if not new_start_node:
            self.robots[r_ind].csp_flag = False
            self.all_csp_flags = False
            self.robots[r_ind].actions.append('wait')
            nodes = [old_start_node]
            self.robots[r_ind].path.append(nodes[-1])
            self.robots[r_ind].dirs.append(old_heading)
            self.GV[nodes[-1]] = self.robots[r_ind].id
            self.GVT[nodes[-1]][r_ind] = self.t+1
            self.robots[r_ind].res_path.append(old_start_node)
            self.update_data(nodes, r_ind)
            return

        self.robots[r_ind].heading = new_heading

        # # actions
        # if not round(dtheta, 4) == 0:
        #     self.robots[r_ind].actions.append('turn')
        #     self.robots[r_ind].dirs.append(self.robots[r_ind].heading)
        #     self.robots[r_ind].path.append(old_start_node)
        #     self.robots[r_ind].res_path.append(old_start_node)
        #     nodes = [old_start_node]
        #     k = 1
        # else:
        nodes_t = []
        nodes = []
        k = 0

        # new start node and move
        self.robots[r_ind].actions.append('move')
        self.robots[r_ind].start['node'] = new_start_node
        self.robots[r_ind].path.append(new_start_node)
        self.robots[r_ind].dirs.append(self.robots[r_ind].heading)
        slx = self.model.nodes.x[self.robots[r_ind].s_last]
        sly = self.model.nodes.y[self.robots[r_ind].s_last]
        x = self.model.nodes.x[new_start_node]
        y = self.model.nodes.y[new_start_node]
        self.robots[r_ind].res_path.append(new_start_node)
        self.robots[r_ind].km = self.robots[r_ind].km + distance(x, y, slx, sly, self.model.dist_type)
        self.robots[r_ind].s_last = new_start_node

        # reservation
        if new_start_node != self.robots[r_ind].goal_node:
            s = new_start_node
            h = new_heading
            nodes.append(s)
            nodes_t.append(s)
            while s != self.robots[r_ind].goal_node and len(nodes_t) < (self.model.pred_len_t+k+1):
                step += 1
                s, h, _ = self.next_node(s, h, r_ind, step)
                if s is None:
                    nodes = [new_start_node]
                    nodes_t = [new_start_node]
                    print("Failed to")
                    break
                nodes_t.append(s)
                if len(nodes) < (self.model.pred_len+k+1):
                    nodes.append(s)
        else:
            s = self.robots[r_ind].goal_node
            self.is_complete[r_ind] = 1
            nodes.append(s)
            nodes_t.append(s)

        # update GV of new path
        for node in nodes:
            self.GV[node] = self.robots[r_ind].id

        #
        step = 1
        for s in nodes_t:
            self.GVT[s][r_ind] = self.t + step
            self.robots[r_ind].pred_path_t.append(s)
            step += 1

        # update data
        self.update_data(nodes, r_ind)

        # # update time
        # self.action_time_fix(r_ind, dtheta, k)

        return

    # =================================================================================================
    # =================================================================================================
    # =================================================================================================

    def top_key(self, r_ind):

        keys = np.array([[np.random.rand(1)[-1], op.key[1], op.key[0]] for op in self.open[r_ind].list])
        ind = np.lexsort(keys.T)
        top_node = self.open[r_ind].list[ind[0]]
        top_node.ind = ind[0]
        return top_node

    def compare_keys(self, key1, key2):
        result = True
        if key1[0] > key2[0]:
            result = False
        elif key1[0] == key2[0]:
            if key1[1] >= key2[1]:
                result = False
        return result

    def compute_shortest_path(self, r_ind):

        csp_flag = True

        # start
        start = self.robots[r_ind].start

        # select top key
        top_node = self.top_key(r_ind)

        # update start_key
        c = min(self.robots[r_ind].G[start['node']], self.robots[r_ind].RHS[start['node']])
        start['key'] = [c+self.robots[r_ind].km, c]

        while self.compare_keys(
                top_node.key, start['key']) or (
                self.robots[r_ind].RHS[start['node']] != self.robots[r_ind].G[start['node']]):
            csp_flag = True
            k_old = top_node.key
            k_new = min(self.robots[r_ind].G[top_node.node], self.robots[r_ind].RHS[top_node.node]) + \
                np.array([top_node.h_cost+self.robots[r_ind].km, 0])

            # remove topkey from open
            self.open[r_ind].list.pop(top_node.ind)
            self.open[r_ind].nodes.pop(top_node.ind)
            self.open[r_ind].count = self.open[r_ind].count - 1

            # update vertex
            update_list = self.model.predecessors[top_node.node]
            if self.compare_keys(k_old, k_new):
                self.open[r_ind].list.append(top_node)
                self.open[r_ind].list[-1].key = k_new
                self.open[r_ind].count += 1
                self.open[r_ind].nodes.append(top_node.node)
            else:
                if self.robots[r_ind].G[top_node.node] > self.robots[r_ind].RHS[top_node.node]:
                    self.robots[r_ind].G[top_node.node] = self.robots[r_ind].RHS[top_node.node]
                else:
                    self.robots[r_ind].G[top_node.node] = np.inf
                    update_list = np.append(update_list, top_node.node)
                self.update_vertex(update_list, r_ind=r_ind)

            #
            if top_node.node == self.robots[r_ind].start['node'] and self.robots[r_ind].RHS[self.robots[r_ind].start['node']] == np.inf:
                csp_flag = False
                break
            #
            if not self.open[r_ind].list:
                break

            # select top key
            top_node = self.top_key(r_ind)

            # update start_key
            c = min(self.robots[r_ind].G[start['node']], self.robots[r_ind].RHS[start['node']])
            start['key'] = [c+self.robots[r_ind].km, c]

        if self.robots[r_ind].RHS[self.robots[r_ind].start['node']] == np.inf:
            csp_flag = False

        self.robots[r_ind].csp_flag = csp_flag
