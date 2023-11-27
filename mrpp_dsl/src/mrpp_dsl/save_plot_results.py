import os
import json
import numpy
import matplotlib.pyplot as plt
from mrpp_dsl.plotter import Plotter


class NpEncoder(json.JSONEncoder):
    def default(self, obj):
        if isinstance(obj, numpy.integer):
            return int(obj)
        if isinstance(obj, numpy.floating):
            return float(obj)
        if isinstance(obj, numpy.ndarray):
            return obj.tolist()
        return super(NpEncoder, self).default(obj)


def save_obj_to_json(model):
    save_path = "/home/piotr/mori_ws/src/mr_guidance/mrpp_dsl/Data/"
    with open(save_path+'jsonObst.json', 'w') as f:
        jsonObst = json.dump(model.obsts.__dict__, f, cls=NpEncoder)

    jsonRobots = [{"xs": r.xs, "ys": r.ys, "heading": r.heading} for r in model.robots]
    with open(save_path+'jsonRobots.json', 'w') as f:
        jsonRobots = json.dump(jsonRobots, f, cls=NpEncoder)

    return jsonRobots, jsonObst


def save_plot_results(model, eval_obj):

    #
    do_print = True
    do_plot = True
    do_print = True
    do_anim = False
    do_save_json = False
    do_save_plot = True
    save_path = "/home/piotr/mori_ws/src/mr_guidance/mrpp_dsl/Data/Figs/"
    save_name = "mrpp_1"
    save_full_path = os.path.join(save_path, save_name)

    if do_plot:
        plotter = Plotter(model)
        if not do_anim:
            # plot
            plotter.plot_solution(eval_obj.paths)
            if do_save_plot:
                plt.savefig(save_full_path+".svg", format='svg', dpi=1200)
        else:
            # animation
            plotter.plot_anim(eval_obj.paths)
            if do_save_plot:
                plotter.anim.save(save_full_path+'.gif', fps=2)
        plt.show()

    if do_print:
        print("\n----- Results -----")
        print('makespan: ', str(eval_obj.makespan))
        print('max_steps: ', str(eval_obj.max_steps))
        print('proc_time: ', str(eval_obj.proc_time))
        print('total_turns: ', str(eval_obj.total_turns))
        print('total_length: ', str(eval_obj.total_length))
        print('total_angles: ', str(eval_obj.total_angles))
        print('total_turns: ', str(eval_obj.total_turns))
        print('max_time: ', str(eval_obj.max_time))
        print("-------------------")

        # i = 2
        # path = eval_obj.paths[i]
        # print(len(path.actions), '\n', path.actions)
        # print(len(path.times), '\n', path.times)
        # print("======")
        # print("nodes", path.nodes)
        # print("len actions ", len(path.actions))
        # print("======")
        # print(path.dirs)
        # print("======")
        # print(path.headings)
        # print("======")
        # print(path.headings_rad)

    if do_save_json:
        [jsonRobots, jsonMap] = save_obj_to_json(model)
