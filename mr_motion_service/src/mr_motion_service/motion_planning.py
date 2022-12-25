#! /usr/bin/env python

# pyright: reportMissingImports=false

# from mrpp_dsl.final_path import Path
import rospy
import copy
import actionlib
import numpy as np
from std_msgs.msg import Int32
from mrpp_dsl.distance import distance
from update_vertex import update_vertex
from mrpp_dsl.turn_cost import turn_cost
from waypoint_track import WayPointsTrack
from compute_shortest_path import compute_shortest_path
from mr_motion_service.srv import GVUpdate, GVUpdateRequest
from mr_motion_service.msg import WPTrackAction, WPTrackGoal

class Path(object):
    def __init__(self):
        self.x = 0
        self.y = 0
        self.node = 0
        self.theta = 0


class PathData(object):
    def __init__(self):
        self.heading = []
        self.res_path = []
        self.path = []

    def add_data(self):
        self.heading.append([])
        self.res_path.append([])
        # if len(self.res_path)>1:
        #     self.path = list(set(self.path)|set(self.res_path[-2]))


class MotionPlanning(object):
    def __init__(self, model, gv, robot, action_params):

        # preallocation
        self.x = []
        self.y = []
        self.z = 0
        
        # attributes
        self.gv = gv
        self.model = model
        self.robot = robot
        self.action_params = action_params
        self.ns = self.action_params.name_space
        self.goal_neighbors = self.model.predecessors[self.robot.goal_node]

        self.pp_success = False         # in path planning
        self.pp_complete = False        # in path planning
        self.plan_flag = True           # need pp?
        self.is_reached = False         # in motion planning, for robot motion action result

        self.wpt_ac_name = self.ns + '/wp_track'

        # start node
        pstart = Path()
        pstart.x = self.robot.xs*self.model.path_unit
        pstart.y = self.robot.ys*self.model.path_unit
        pstart.node = self.robot.start_node
        pstart.theta = self.robot.heading

        # goal
        goal = WPTrackGoal()
        goal.goal = self.robot.goal_node

        # path data obj
        self.pd_obj = PathData()

        # update GV client
        self.up_gv_req = GVUpdateRequest()
        self.up_gv_req.id = self.robot.id
        self.up_gv_client = rospy.ServiceProxy(self.model.gv_srv_name, GVUpdate)

        # waypoint track action object
        print(self.ns, ": Creating Action Server (" + self.wpt_ac_name + ") ... ")
        wp = WayPointsTrack(self.action_params, pstart)

        # WPTrack action client /r#/wp_track
        self.client = actionlib.SimpleActionClient(self.wpt_ac_name, WPTrackAction)
        self.client.wait_for_server()
        self.client.send_goal(goal, feedback_cb=self.feedback_callback)
        rospy.sleep(2)
        #  #------------------------------- while ----------------------------------------- # #
        flag = True
        self.plan_flag = True
        # start node
        self.robot = robot
        pstart = Path()
        pstart.x = self.robot.xs*self.model.path_unit
        pstart.y = self.robot.ys*self.model.path_unit
        pstart.node = self.robot.start_node
        pstart.theta = self.robot.heading
        wp.path = [pstart]
        while flag:

            if self.plan_flag and not self.pp_complete:
                self.adapted_dstarlite()

                while not self.pp_success:
                    # print(self.ns, "adapted_dstarlite was not successful ! ----------------")
                    self.adapted_dstarlite()
                    rospy.sleep(0.1)

                # print(self.ns, "new path by adapted_dstarlite, sending to wp_track ...")
                new_path = self.new_path()
                # print(self.ns, [(p.x, p.y) for p in new_path])
                self.plan_flag = False
                wp.add_path(new_path)

            # status in motion planning
            if wp.failure:
                self.is_reached = False
                print(self.ns, "wp.failure !!!")
                break
            elif self.is_reached:
                wp.last = True
                print(self.ns, "wp.last !!!")
                break
            else:
                pass
                # print(self.ns, "-")
            rospy.sleep(0.1)
        
        self.client.wait_for_result()
        self.x = wp.x
        self.y = wp.y
        self.z = wp.z
        print(self.ns, "exiting MotionPlanning ... ")
        self.client.cancel_all_goals()
        try:
            del wp._as
            del wp
        except:
            print("33333333333")

    # *********************  feedback_callback  &  add_path  **************************************** #

    def feedback_callback(self, feedback):
        self.plan_flag = feedback.plan_flag

        if feedback.node != -1:
            self.gv.GV[feedback.node] = 0
            self.model.GVcolor[feedback.node] = 0
            to_update = set(self.model.predecessors[feedback.node]) | {feedback.node}
            to_update = [int(t) for t in to_update]
            req = GVUpdateRequest()
            req.id = self.robot.id
            for a in to_update:
                req.nodes.append(a)
            rospy.wait_for_service(self.model.gv_srv_name)
            self.up_gv_client(req)

            if feedback.node in self.goal_neighbors and self.pp_complete:
                self.gv.GV[self.robot.goal_node] = self.robot.id
                # self.model.GVcolor[self.robot.goal_node] = self.robot.id 
                to_update2 = set(self.goal_neighbors) | {self.robot.goal_node}
                to_update2 = [int(t) for t in to_update2]
                req = GVUpdateRequest()
                req.id = self.robot.id
                for a in to_update2:
                    req.nodes.append(a)
                rospy.wait_for_service(self.model.gv_srv_name)
                self.up_gv_client(req)
                self.is_reached = True


    def new_path(self):
        path = []
        for n, t in zip(self.pd_obj.res_path[-1], self.pd_obj.heading[-1]):
            p = Path()
            p.x = self.model.nodes.x[n]*self.model.path_unit
            p.y = self.model.nodes.y[n]*self.model.path_unit
            p.theta = t
            p.node = n
            path.append(p)
        return path

    # ***********************  adapted_dstarlite  ************************************* #

    def adapted_dstarlite(self):

        # compute shortest path
        if self.robot.open.list != []:
            compute_shortest_path(self.gv, self.robot, self.model)

        # not successful
        if self.robot.csp_flag == False:
            nodes = [self.robot.start['node']]
            self.gv.GV[self.robot.start['node']] = self.robot.id
            self.model.GVcolor[self.robot.start['node']] = self.robot.id + 0.5
            self.update_data(nodes)
            self.pp_success = False
            return

        self.pp_success = True
        sn = self.robot.start['node']
        self.pd_obj.add_data()
        nodes = [sn]
        while len(nodes) < self.model.pred_len:

            # candids for new start node
            succ = self.model.successors[sn]
            succ_ind = [i for i, n in enumerate(succ) if self.gv.GV[n] in [0, self.robot.id]]
            # succ_ind = [i for i, n in enumerate(succ) if (self.gv.GV[n] in [0, self.robot.id] and n not in self.pd_obj.path)]
            # if len(succ_ind)==0:
            #     nodes = [self.robot.start['node']]
            #     self.gv.GV[self.robot.start['node']] = self.robot.id
            #     self.model.GVcolor[self.robot.start['node']] = self.robot.id + 0.5
            #     self.update_data(nodes)
            #     self.pp_success = False
            #     return
            candids = succ[succ_ind]

            # next node
            succ_c = self.model.succ_cost[sn][succ_ind]
            succ_g = np.array(self.robot.G[candids])
            c1 = succ_c+succ_g

            # tiebreaking value
            dtheta = turn_cost(sn, candids, self.model, self.robot.heading)
            if self.model.expand_method == 'random':
                tie_breaker = np.random.rand(len(candids))
            elif self.model.expand_method == 'heading':
                tie_breaker = np.abs(dtheta)

            c2 = [tie_breaker, c1]
            inds = np.lexsort(c2)
            dtheta = dtheta[inds[0]]
            self.robot.heading = self.robot.heading + dtheta
            if self.robot.heading> np.pi:
                self.robot.heading = self.robot.heading - np.pi*2
            elif self.robot.heading<-np.pi:
                self.robot.heading = self.robot.heading + np.pi*2

            # actions
            sn = candids[inds[0]]
            nodes.append(sn)

            if len(self.pd_obj.res_path[-1]) < self.model.res_len:
                self.pd_obj.res_path[-1].append(sn)
                self.pd_obj.heading[-1].append(self.robot.heading)
                sl = sn

                if sn == self.robot.goal_node:
                    self.pp_complete = True

            #
            if sn == self.robot.goal_node:
                break

        # update km and s_last and start
        self.robot.start['node'] = sl
        slx = self.model.nodes.x[self.robot.s_last]
        sly = self.model.nodes.y[self.robot.s_last]
        x = self.model.nodes.x[self.robot.start['node']]
        y = self.model.nodes.y[self.robot.start['node']]
        self.robot.km = self.robot.km + distance(x, y, slx, sly, self.model.dist_type)
        self.robot.s_last = sl

        # update GV of new path
        for ii, node in enumerate(nodes):
            self.gv.GV[node] = self.robot.id
            self.model.GVcolor[node] = self.robot.id
            if ii <self.model.res_len:
                self.model.GVcolor[node] = self.robot.id + 0.5

        # update data
        self.update_data(nodes)

    # ***************************  update_data  ************************************ #

    def update_data(self, nodes):
        # nodes = nodes[self.model.res_len:]
        if len(self.robot.pred_path) == 1 and self.robot.pred_path[0] == self.robot.start_node:
            to_free = set()
            old_pred = set()
        else:
            ind = self.robot.pred_path.index(nodes[0])
            old_pred = set(self.robot.pred_path[ind:])
            old_pred2 = copy.copy(old_pred)
            to_free = old_pred2.difference(set(nodes))

        to_occ = set(nodes).difference(old_pred)        

        # to_free
        for n in list(to_free):
            if self.gv.GV[n] == self.robot.id:
                self.gv.GV[n] = 0
                self.model.GVcolor[n] = 0

        # nodes to update for other robots
        update1 = list(to_free | to_occ)

        # pred path
        self.robot.pred_path = nodes #[self.model.res_len:]

        # add predecessors
        neighbors = []
        for i in update1:
            neighbors.extend(self.model.predecessors[i])
        to_update = list(set(update1) | set(neighbors))

        to_update = [int(t) for t in to_update]
        req = GVUpdateRequest()
        req.id = self.robot.id
        for a in to_update:
            req.nodes.append(a)

        rospy.wait_for_service(self.model.gv_srv_name)
        self.up_gv_client(req)
