import time
import numpy as np
from copy import deepcopy
from mrpp_dsl.evaluate import Path
from mrpp_dsl.utils import distance
from mrpp_dsl.utils import turn_cost
from mrpp_dsl.utils import TopNode, Open


class MRPP:
    def __init__(self, model):

        self.model = model
        self.GV = self.model.GV
        del self.model.GV
        self.initialize()
        self.main()

    def initialize(self):
        self.success = False
        self.open = []
        self.paths = []
        self.robots = []
        self.update_list = []
        self.iters_proc_time = []
        self.end_time = None
        self.start_time = None
        self.proc_times = None
        for robot in self.model.robots:
            self.GV[robot.start_node] = robot.id
            self.robots.append(deepcopy(robot))
            self.update_list.append([])
            # open
            top_node = TopNode()
            top_node.node = robot.goal_node
            top_node.h_cost = distance(robot.xs, robot.ys, robot.xt, robot.yt, self.model.dist_type2)
            top_node.key = [top_node.h_cost+0, 0]
            top_node.ind = 0
            self.open.append(Open(top_node))
        del self.model.robots
        # environment changes
        self.update_list.append([])

    def main(self):

        self.t = 1  # for environment change
        self.k = 0  # for failure check
        iters_proc_time = []  # run time of each iteration
        self.ac_time = 0.00  # action times at the end of each iteration
        robot_list = [i for i in range(self.model.robot_count)]
        self.is_complete = [0 for i in range(self.model.robot_count)]
        self.start_time = time.process_time()

        # # multirobot D*Lite PP
        while 0 in self.is_complete:

            # prioritize_robot_list
            priority_list = self.cal_priority(robot_list)
            # priority_list = cal_priority_time(model, robots, robot_list)

            # loop process time
            t_start = time.process_time()

            # adapted MR DstarLite
            for r in priority_list:

                # ============================================================
                self.adapted_dstarlite(r)
                # ============================================================

                # update Robot list
                if self.is_complete[r] == 2:
                    robot_list.remove(r)

            # loop run time
            iters_proc_time.append(round(time.process_time()-t_start, 3))

            # modify action times
            self.modify_action_times()

            # failure check
            self.t = self.t+1
            is_failed = self.failure_check(robot_list)

            # # update data based on the environmental changes
            # [model, update_list] = update_map(model, update_list, t)

        # end - path data
        self.end_time = time.process_time()
        self.proc_times = round((self.end_time - self.start_time), 4)
        for robot in self.robots:
            self.paths.append(Path(self.model, robot))

    def cal_priority(self, robot_list):
        '''calculate robots priority based on distance'''
        priority_list = []
        dists = np.array([])
        for i in robot_list:
            robot = self.robots[i]
            current_node = robot.path[-1]
            x = self.model.nodes.x[current_node]
            y = self.model.nodes.y[current_node]
            d = distance(x, y, robot.xt, robot.yt, self.model.dist_type)
            dists = np.append(dists, d)
        inds = np.argsort(dists)
        robot_list = np.array(robot_list)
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
        robot_list = np.array(robot_list)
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
        if self.t < 3 or robot_list == []:
            self.k = 0
            return is_failed

        stop_count = 0
        for r in robot_list:
            if self.robots[r].path[-1] == self.robots[r].path[-2]:
                stop_count += 1

        if stop_count == len(robot_list):
            is_failed = True
            if self.k == 4:
                raise ("\n**** failed in path planning for all robots ****")
            else:
                self.k += 1

        if is_failed:
            self.k += 1
        else:
            self.k = 0

        return is_failed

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
        self.robots[r_ind].times.append(round(t, 2))

    # =================================================================================================
    # =================================================================================================

    def update_vertex(self, update_list, r_ind):
        for node in update_list:
            if node != self.robots[r_ind].goal_node:
                if self.GV[node] in [0, self.robots[r_ind].id]:
                    succ = self.model.successors[node]
                    succ_ind = [i for i, n in enumerate(succ) if self.GV[n] in [0, self.robots[r_ind].id]]
                    if not succ_ind == []:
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

            open_nodes = [op.node for op in self.open[r_ind].list]
            if node in open_nodes:
                ind = open_nodes.index(node)
                self.open[r_ind].list.pop(ind)
                self.open[r_ind].count -= 1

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

    def update_map(self, update_list, t):

        if t == 2:
            new_obst_node = 31
            self.GV[new_obst_node] = -1

            for ind, node in enumerate(self.model.predecessors[new_obst_node]):
                self.model.pred_cost[new_obst_node][ind] = np.inf
                suc_ind = np.where(self.model.successors[node] == new_obst_node)
                self.model.succ_cost[node][suc_ind] = np.inf

            update_list[-1] = self.model.predecessors[new_obst_node]

    # =================================================================================================
    # =================================================================================================

    def update_data(self, nodes, r_ind):

        # update res_path
        if self.GV[self.robots[r_ind].res_path[0]] == self.robots[r_ind].id:
            self.GV[self.robots[r_ind].res_path[0]] = 0
        deleted_res = self.robots[r_ind].res_path[0]
        del self.robots[r_ind].res_path[0]

        for n in self.robots[r_ind].res_path:
            self.GV[n] = self.robots[r_ind].id

        # nodes to update for other robots
        update1 = list(set(nodes).symmetric_difference(set(self.robots[r_ind].pred_path)))
        self.robots[r_ind].pred_path = nodes

        # res_path
        if not deleted_res in self.robots[r_ind].res_path:
            update1.append(deleted_res)

        # add predecessors
        neighbors = []
        for i in update1:
            neighbors.extend(self.model.predecessors[i])
        to_update = list(set(update1) | set(neighbors))
        self.update_list[self.robots[r_ind].id-1] = to_update

    def adapted_dstarlite(self, r_ind):

        # update GV for pred_path
        for node in self.robots[r_ind].pred_path:
            if self.GV[node] == self.robots[r_ind].id:
                self.GV[node] = 0

        # update update_list after reaching the goal
        if self.is_complete[r_ind] == 1:
            if len(self.robots[r_ind].res_path) == 1:
                self.is_complete[r_ind] = 2
            nodes = [self.robots[r_ind].start['node']]
            self.GV[self.robots[r_ind].start['node']] = self.robots[r_ind].id
            self.update_data(nodes, r_ind)
            return

        to_update = []
        v = [i for i in range(self.model.robot_count+1) if i != (self.robots[r_ind].id-1)]
        for iv in v:
            to_update = list(set(to_update) | set(self.update_list[iv]))

        # updateVertex
        if to_update != []:
            self.update_vertex(to_update, r_ind)

        # compute shortest path
        if self.open[r_ind].list != []:
            self.compute_shortest_path(r_ind)

        # not successful
        if self.robots[r_ind].csp_flag == False:
            self.robots[r_ind].actions.append('wait')
            nodes = [self.robots[r_ind].start['node']]
            self.robots[r_ind].path.append(nodes[-1])
            self.robots[r_ind].dirs.append(self.robots[r_ind].heading)
            self.GV[self.robots[r_ind].start['node']] = self.robots[r_ind].id
            self.robots[r_ind].res_path.append(self.robots[r_ind].start['node'])
            self.update_data(nodes, r_ind)
            # update time
            self.action_time_fix(r_ind=r_ind, dtheta=0, k=-1)
            return

        # candids for new start node
        succ = self.model.successors[self.robots[r_ind].start['node']]
        succ_ind = [i for i, n in enumerate(succ) if self.GV[n] in [0, self.robots[r_ind].id]]
        candids = succ[succ_ind]

        # new start node
        succ_c = self.model.succ_cost[self.robots[r_ind].start['node']][succ_ind]
        succ_g = np.array(self.robots[r_ind].G[candids])
        c1 = succ_c+succ_g

        # tiebreaking value
        dtheta = turn_cost(self.robots[r_ind].start['node'], candids, self.model, self.robots[r_ind].heading)
        if self.model.expand_method == 'random':
            tie_breaker = np.random.rand(len(candids))
        elif self.model.expand_method == 'heading':
            tie_breaker = np.abs(dtheta)

        c2 = [tie_breaker, c1]
        inds = np.lexsort(c2)
        dtheta = dtheta[inds[0]]
        self.robots[r_ind].heading = self.robots[r_ind].heading + dtheta

        # actions
        if not round(dtheta, 4) == 0:
            self.robots[r_ind].actions.append('turn')
            self.robots[r_ind].dirs.append(self.robots[r_ind].heading)
            self.robots[r_ind].path.append(self.robots[r_ind].start['node'])
            self.robots[r_ind].res_path.append(self.robots[r_ind].start['node'])
            nodes = [self.robots[r_ind].start['node']]
            k = 1
        else:
            nodes = []
            k = 0

        # new start node and move
        self.robots[r_ind].actions.append('move')
        self.robots[r_ind].start['node'] = candids[inds[0]]
        self.robots[r_ind].path.append(self.robots[r_ind].start['node'])
        self.robots[r_ind].dirs.append(self.robots[r_ind].heading)
        slx = self.model.nodes.x[self.robots[r_ind].s_last]
        sly = self.model.nodes.y[self.robots[r_ind].s_last]
        x = self.model.nodes.x[self.robots[r_ind].start['node']]
        y = self.model.nodes.y[self.robots[r_ind].start['node']]
        self.robots[r_ind].res_path.append(self.robots[r_ind].start['node'])
        self.robots[r_ind].km = self.robots[r_ind].km + distance(x, y, slx, sly, self.model.dist_type)
        self.robots[r_ind].s_last = self.robots[r_ind].start['node']

        # reservation
        if self.robots[r_ind].start['node'] != self.robots[r_ind].goal_node:
            s = self.robots[r_ind].start['node']
            nodes.append(s)
            while s != self.robots[r_ind].goal_node and len(nodes) < (self.model.pred_len+k+1):
                succ = self.model.successors[s]
                succ_ind = [i for i, n in enumerate(succ) if self.GV[n] in [0, self.robots[r_ind].id]]
                candids = succ[succ_ind]
                succ_c = self.model.succ_cost[s][succ_ind]
                succ_g = np.array(self.robots[r_ind].G[candids])
                rand_ = np.random.rand(len(candids))
                c1 = succ_c+succ_g
                c2 = [rand_, c1]
                inds = np.lexsort(c2)
                s = candids[inds[0]]
                nodes.append(s)
        else:
            self.is_complete[r_ind] = 1
            nodes.append(self.robots[r_ind].goal_node)

        # update GV of new path
        for node in nodes:
            self.GV[node] = self.robots[r_ind].id

        # update data
        self.update_data(nodes, r_ind)

        # update time
        self.action_time_fix(r_ind, dtheta, k)

        return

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

        while self.compare_keys(top_node.key, start['key']) or self.robots[r_ind].RHS[start['node']] != self.robots[r_ind].G[start['node']]:
            csp_flag = True
            k_old = top_node.key
            k_new = min(self.robots[r_ind].G[top_node.node], self.robots[r_ind].RHS[top_node.node]) + \
                np.array([top_node.h_cost+self.robots[r_ind].km, 0])

            # remove topkey from open
            self.open[r_ind].list.pop(top_node.ind)
            self.open[r_ind].count = self.open[r_ind].count - 1

            # update vertex
            update_list = self.model.predecessors[top_node.node]
            if self.compare_keys(k_old, k_new):
                self.open[r_ind].list.append(top_node)
                self.open[r_ind].list[-1].key = k_new
                self.open[r_ind].count += 1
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
            if self.open[r_ind].list == []:
                break

            # select top key
            top_node = self.top_key(r_ind)

            # update start_key
            c = min(self.robots[r_ind].G[start['node']], self.robots[r_ind].RHS[start['node']])
            start['key'] = [c+self.robots[r_ind].km, c]

        if self.robots[r_ind].RHS[self.robots[r_ind].start['node']] == np.inf:
            csp_flag = False

        self.robots[r_ind].csp_flag = csp_flag
