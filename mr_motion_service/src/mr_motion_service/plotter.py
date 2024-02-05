import matplotlib.pyplot as plt
import matplotlib.patches as patches


class Plotter:
    def __init__(self, model) -> None:
        self.model = model
        self.plot_model()

    def plot_model(self, robots=None):
        self.fig, self.ax = plt.subplots(1, 1)
        self.ax.set_title('MRPP')
        self.ax.axis("off")
        self.ax.axis('equal')
        self.ax.axis([self.model.map.x_min-1, self.model.map.x_max+1,
                      self.model.map.y_min-1, self.model.map.y_max+1])

        #     # robots start and target nodes
        #     colors = plt.cm.get_cmap('rainbow', len(robots))  # model.robot_count
        #     for i, robot in enumerate(robots):
        #         ax.plot(robot.xs, robot.ys, marker='s',
        #                 markeredgecolor=colors(i), markerfacecolor=colors(i))
        #         ax.plot(robot.xt, robot.yt, marker='p',
        #                 markeredgecolor=colors(i), markerfacecolor=colors(i))
        #         # text
        #         ax.text(robot.xs, robot.ys, str(i+1),
        #                 {'fontsize': 10, 'fontweight': 'normal', 'horizontalalignment': 'center', 'fontname': 'serif'})
        #         ax.text(robot.xt, robot.yt, str(i+1),
        #                 {'fontsize': 10, 'fontweight': 'normal', 'horizontalalignment': 'center', 'fontname': 'serif'})

        # # Obstacles
        for i in range(self.model.obsts.count):
            self.ax.plot(self.model.obsts.x, self.model.obsts.y, 'o',
                         markersize=5, markeredgecolor='k', markerfacecolor='k')

        # Walls
        lx = self.model.map.x_max-self.model.map.x_min + 1
        ly = self.model.map.y_max-self.model.map.y_min + 1
        rect = patches.Rectangle((self.model.map.x_min-0.5, self.model.map.y_min-0.5),
                                 lx, ly, linewidth=2, edgecolor='k', facecolor='none')
        self.ax.add_patch(rect)

    def plot_paths(self, paths):
        colors = plt.cm.get_cmap('rainbow', len(paths))
        for k, v in paths.items():
            self.ax.plot(v[0], v[1], color=colors(k))
