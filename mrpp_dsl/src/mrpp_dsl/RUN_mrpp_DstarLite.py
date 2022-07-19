from main_time import main  # main_time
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
           'expand_method': 'heading', 'res_len': 1000}
model = CreateDstarLiteModel(setting)

# # mrpp dstar lite
[paths, times, robot_count] = main(model)

# collision check
collision_check(paths)

# results
tpl = 0
tps = 0
tpt = 0
makespan = 0
run_time = sum(times)
for p in paths:
    tpl += p.length
    tps += p.smoothness
    tpt += p.turns
    makespan = max(makespan, p.makespan)


# print results
print('tpl: ', str(tpl))
print('tps: ', str(tps))
print('tpt: ', str(tpt))
print('makespan: ', str(makespan))
print('run_time: ', str(run_time))

# # results-json
# [jsonRobots, jsonMap] = results(model)

# i = 1
# print(paths[i].actions)
# print("len actions ", len(paths[i].actions))
# print("======")
# print(paths[i].headings)
# print("len headings ", len(paths[i].headings))
# print("======")
# print(paths[i].nodes)
# print("len nodes ", len(paths[i].nodes))

# plot
fig, ax = plot_model(model)
plot_solution(paths, ax)
plt.show()

# # animation
# fig, ax = plot_model(model)
# animation = PlotAnimation1(fig, ax, paths)
# animation.anim.save('results/animation2.gif', fps=4)
# plt.show()
