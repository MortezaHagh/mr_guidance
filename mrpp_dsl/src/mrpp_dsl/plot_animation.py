# plotAnimation1: head and tale

import matplotlib.pyplot as plt
import matplotlib.animation as animation


class PlotAnimation1(object):

    def __init__(self, fig, ax, paths):

        self.ax = ax
        self.fig = fig
        self.paths = paths

        robot_count = len(paths)
        colors = plt.cm.get_cmap('rainbow', robot_count)
        line = [0 for i in range(2*robot_count)]

        self.path_lens = [len(p.x) for p in paths]
        self.lmax = max(self.path_lens)

        for i, p in enumerate(paths):
            line[i], = self.ax.plot(p.x[0], p.y[0], 'o',
                                    markerfacecolor=colors(i), markeredgecolor=colors(i), markersize=5)

            line[i+robot_count], = self.ax.plot(
                p.x[0:2], p.y[0:2], color=colors(i), linewidth=2)

        self.robot_count = robot_count
        self.line = line
        self.animate()

    def ani_init(self):  # only required for blitting to give a clean slate.
        for i in range(2*self.robot_count):
            self.line[i].set_data([], [])
        return self.line

    def ani_update(self, i):
        for r in range(2*self.robot_count):
            if r < self.robot_count:
                if i < self.path_lens[r]:
                    x = self.paths[r].x[i]
                    y = self.paths[r].y[i]
                    self.line[r].set_data(x, y)
            else:
                if i < self.path_lens[r-self.robot_count]:
                    x = self.paths[r-self.robot_count].x[i-1:i+1]
                    y = self.paths[r-self.robot_count].y[i-1:i+1]
                    self.line[r].set_data(x, y)

        return self.line

    def animate(self):
        self.anim = animation.FuncAnimation(
            self.fig, self.ani_update, init_func=self.ani_init, frames=self.lmax, repeat=False, interval=500, blit=True)
