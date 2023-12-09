from main import main  # main_time, main, main_0
from results import results
import matplotlib.pyplot as plt
from plot_model import plot_model
from plot_solution import plot_solution
from plot_animation import PlotAnimation1
from collision_check import collision_check
from create_mrdsl_model import CreateDstarLiteModel

# dist_type: manhattan or euclidean
# expand_method: random or heading
setting = {'adj_type': '4adj', 'dist_type': 'manhattan', 'dist_type2': 'manhattan',
           'expand_method': 'heading', 'res_len': 4, 'pred_len': 3, 'edge_time': 6, 'map_id': 5}

# model
model = CreateDstarLiteModel(setting)

# # mrpp dstar lite
[paths, run_times, robot_count] = main(model)

# collision check
collision_check(paths)

# results
tp_len = 0
tp_angle = 0
tp_turns = 0
makespan = 0
max_time = 0
run_time = round(sum(run_times), 3)
for p in paths:
    tp_len += p.length
    tp_angle += p.smoothness
    tp_turns += p.turns
    makespan = max(makespan, p.makespan)
    max_time = max(max_time, p.times[-1])

# print results
print("\n----- Results -----")
print('tp_len: ', str(tp_len))
print('tp_angle: ', str(tp_angle))
print('tp_turns: ', str(tp_turns))
print('makespan: ', str(makespan))
print('run_time: ', str(run_time))
print('max_time: ', str(max_time))
print("-------------------")

# # results-json
# [jsonRobots, jsonMap] = results(model)

# i = 0
# print(len(paths[i].actions), '\n', paths[i].actions)
# print(len(paths[i].times), '\n', paths[i].times)
# print("len actions ", len(paths[i].actions))
# print("======")
# print(paths[i].dirs)
# print("======")
# print(paths[i].headings)
# print("======")
# print(paths[i].headings_rad)

# plot
fig, ax = plot_model(model)
plot_solution(paths, ax)
plt.show()

# # animation
# fig, ax = plot_model(model)
# animation = PlotAnimation1(fig, ax, paths)
# animation.anim.save('results/animation2.gif', fps=4)
# plt.show()
