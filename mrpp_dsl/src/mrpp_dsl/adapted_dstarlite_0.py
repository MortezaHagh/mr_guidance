import numpy as np
from mrpp_dsl.distance import distance
from mrpp_dsl.turn_cost import turn_cost
from mrpp_dsl.update_vertex import update_vertex
from mrpp_dsl.compute_shortest_path import compute_shortest_path


def update_data(nodes, robot, model):
    # nodes to update for other robots
    update1 = list(set(nodes).symmetric_difference(set(robot.pred_path)))
    robot.pred_path = nodes
    neighbors = []
    for i in update1:
        neighbors.extend(model.predecessors[i])
    to_update = list(set(update1) | set(neighbors))
    return to_update, robot


def adapted_dstarlite(model, open, robot, is_complete, update_list):

    # update GV for previous path
    for node in robot.pred_path:
        if model.GV[node] == robot.id:
            model.GV[node] = 0

    to_update = []
    v = [i for i in range(model.robot_count+1) if i != (robot.id-1)]
    for iv in v:
        to_update = list(set(to_update) | set(update_list[iv]))

    # updateVertex
    if to_update != []:
        [open, robot] = update_vertex(open, robot, model, to_update)

    # compute shortest path
    if open.list != []:
        [open, robot] = compute_shortest_path(open, robot, model)

    # not successful
    if robot.csp_flag == False:
        nodes = [robot.start['node']]
        robot.path.append(nodes[-1])
        robot.dirs.append(robot.heading)
        model.GV[robot.start['node']] = robot.id
        [update_list[robot.id-1], robot] = update_data(nodes, robot, model)
        return model, open, robot, is_complete, update_list

    # candids for new start node
    succ = model.successors[robot.start['node']]
    succ_ind = [i for i, n in enumerate(succ) if model.GV[n] in [0, robot.id]]
    candids = succ[succ_ind]

    # new start node
    succ_c = model.succ_cost[robot.start['node']][succ_ind]
    succ_g = np.array(robot.G[candids])
    c1 = succ_c+succ_g

    # tiebreaking value
    if model.expand_method == 'random':
        tie_breaker = np.random.rand(len(candids))
    elif model.expand_method == 'heading':
        dtheta = turn_cost(robot.start['node'], candids, model, robot.heading)
        tie_breaker = np.abs(dtheta)

    c2 = [tie_breaker, c1]
    inds = np.lexsort(c2)
    dtheta = dtheta[inds[0]]
    robot.heading = robot.heading + dtheta

    # new start node and move
    robot.start['node'] = candids[inds[0]]
    robot.path.append(robot.start['node'])
    robot.dirs.append(robot.heading)
    slx = model.nodes.x[robot.s_last]
    sly = model.nodes.y[robot.s_last]
    x = model.nodes.x[robot.start['node']]
    y = model.nodes.y[robot.start['node']]
    robot.km = robot.km + distance(x, y, slx, sly, model.dist_type)
    robot.s_last = robot.start['node']

    # reservation
    if robot.start['node'] != robot.goal_node:
        s = robot.start['node']
        nodes = [s]
        while s != robot.goal_node and len(nodes) < model.res_len:
            succ = model.successors[s]
            succ_ind = [i for i, n in enumerate(
                succ) if model.GV[n] in [0, robot.id]]
            candids = succ[succ_ind]
            succ_c = model.succ_cost[s][succ_ind]
            succ_g = np.array(robot.G[candids])
            rand_ = np.random.rand(len(candids))
            c1 = succ_c+succ_g
            c2 = [rand_, c1]
            inds = np.lexsort(c2)
            s = candids[inds[0]]
            nodes.append(s)
    else:
        is_complete = True
        nodes = [robot.goal_node]

    # update GV of new path
    for node in nodes:
        model.GV[node] = robot.id

    [update_list[robot.id-1], robot] = update_data(nodes, robot, model)

    return model, open, robot, is_complete, update_list
