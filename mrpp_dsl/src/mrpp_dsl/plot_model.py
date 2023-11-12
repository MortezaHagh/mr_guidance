import matplotlib.pyplot as plt


def plot_model(model):
    fig, ax = plt.subplots(1, 1)
    ax.set_title('MRPP')
    ax.axis("off")
    ax.axis('equal')
    ax.axis([model.map.x_min-1, model.map.x_max+1,
            model.map.y_min-1, model.map.y_max+1])

    # robots start and target nodes
    colors = plt.cm.get_cmap('rainbow', model.robot_count)
    for i, robot in enumerate(model.robots):
        ax.plot(robot.xs, robot.ys, marker='s', markersize=10,
                markeredgecolor=colors(i), markerfacecolor=colors(i))
        ax.plot(robot.xt, robot.yt, marker='p', markersize=10,
                markeredgecolor=colors(i), markerfacecolor=colors(i))
        # text
        ax.text(robot.xs, robot.ys, str(i+1),
                {'fontsize': 10, 'fontweight': 'normal', 'horizontalalignment': 'center', 'fontname': 'serif'})
        ax.text(robot.xt, robot.yt, str(i+1),
                {'fontsize': 10, 'fontweight': 'normal', 'horizontalalignment': 'center', 'fontname': 'serif'})

    # # Obstacles
    ax.plot(model.obst.x, model.obst.y, 'o',  markersize=5,markeredgecolor='k', markerfacecolor='k')
#     for i in range(model.nodes.count):
#         x = model.nodes.x[i]
#         y =  model.nodes.y[i]
#         ax.text(x,y+0.1, str(x)+"/"+str(y),
#                 {'fontsize': 8, 'fontweight': 'normal', 'horizontalalignment': 'center', 'fontname': 'serif'})


    # Walls
    ax.plot([model.map.x_min-0.5, model.map.x_min-0.5],
            [model.map.y_min-0.5, model.map.y_max+0.5], color='k', linewidth=4)
    ax.plot([model.map.x_min-0.5, model.map.x_max+0.5],
            [model.map.y_max+0.5, model.map.y_max+0.5], color='k', linewidth=4)
    ax.plot([model.map.x_max+0.5, model.map.x_max+0.5],
            [model.map.y_max+0.5, model.map.y_min-0.5], color='k', linewidth=4)
    ax.plot([model.map.x_max+0.5, model.map.x_min-0.5],
            [model.map.y_min-0.5, model.map.y_min-0.5], color='k', linewidth=4)

    return fig, ax


if __name__ == '__main__':
    from create_model import CreateModel
    model = CreateModel()
    plot_model(model)
    plt.show()
