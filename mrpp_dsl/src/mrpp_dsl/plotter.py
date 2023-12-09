import time
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import matplotlib.animation as animation


class Plotter:
    def __init__(self, model):
        # plt.ion()
        self.fig, self.ax = plt.subplots(1, 1)  # , figsize=(5, 5)
        # self.ax.set_title('MRPP')
        self.ax.axis('equal')
        self.ax.axis("off")
        self.ax.axis([model.map.x_min-1, model.map.x_max+1,
                      model.map.y_min-1, model.map.y_max+1])
        self.model = model
        self.plot_model()

    def plot_model(self):

        # robots start and target nodes
        colors = plt.cm.get_cmap('rainbow', self.model.robot_count)
        self.colors = colors
        for i, robot in enumerate(self.model.robots):
            self.ax.plot(robot.xs, robot.ys, marker='s', markersize=6,
                         markeredgecolor=colors(i), markerfacecolor=colors(i))
            self.ax.plot(robot.xt, robot.yt, marker='p', markersize=7,
                         markeredgecolor=colors(i), markerfacecolor=colors(i))
            # text
            shif = 0.15
            # self.ax.text(
            #     robot.xs+shif, robot.ys+shif, "r"+str(i + 1),
            #     {'fontsize': 10, 'fontweight': 'normal', 'horizontalalignment': 'center', 'fontname': 'serif'})
            # self.ax.text(
            #     robot.xt+shif, robot.yt+shif, "r"+str(i + 1)+"g1",
            #     {'fontsize': 10, 'fontweight': 'normal', 'horizontalalignment': 'center', 'fontname': 'serif'})

        # # Obstacles
        self.ax.plot(self.model.obsts.x, self.model.obsts.y, 'o',
                     markersize=8, markeredgecolor='k', markerfacecolor='k')

        # Walls
        lx = self.model.map.x_max-self.model.map.x_min + 1
        ly = self.model.map.y_max-self.model.map.y_min + 1
        rect = patches.Rectangle((self.model.map.x_min-0.5, self.model.map.y_min-0.5),
                                 lx, ly, linewidth=2, edgecolor='k', facecolor='none')
        self.ax.add_patch(rect)

    def plot_solution(self, paths):
        colors = plt.cm.get_cmap('rainbow', len(paths))
        for i, p in enumerate(paths):
            self.ax.plot(p.x, p.y, color=colors(i), linewidth=1)
            self.ax.plot(p.x, p.y, 'o', markersize=3,
                         markeredgecolor=colors(i), markerfacecolor=colors(i))

    def plot_anim(self, paths):
        self.paths = paths
        robot_count = self.model.robot_count
        line = [0 for i in range(2*robot_count)]
        self.path_lens = [len(p.x) for p in paths]
        self.lmax = max(self.path_lens)

        for i, p in enumerate(paths):
            line[i], = self.ax.plot(p.x[0], p.y[0], 'o', markerfacecolor=self.colors(i),
                                    markeredgecolor=self.colors(i), markersize=3)
            line[i+robot_count], = self.ax.plot(p.x[0:2], p.y[0:2],
                                                color=self.colors(i), linewidth=2)

        self.robot_count = robot_count
        self.line = line
        self.animate()

    def ani_init(self):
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
            self.fig, self.ani_update, init_func=self.ani_init, frames=self.lmax, repeat=False, interval=500,
            blit=True)

    def update1(self, nodes):
        x = [self.model.nodes.x[n] for n in nodes]
        y = [self.model.nodes.y[n] for n in nodes]
        n = len(x)
        self.lineu = []
        for i in range(n):
            line1, = self.ax.plot([x[i], x[i]], [y[i], y[i]], '-o', color=self.colors(i), markersize=3)
            self.lineu.append(line1)

    def update2(self, nodes):

        x = [self.model.nodes.x[n] for n in nodes]
        y = [self.model.nodes.y[n] for n in nodes]

        for i, l in enumerate(self.lineu):
            # updating data values
            l.set_xdata(x[i])
            l.set_ydata(y[i])

        # drawing updated values
        self.fig.canvas.draw()
        self.fig.canvas.flush_events()
        time.sleep(0.1)

    def update3(self, robots, t):
        """all robot paths
        """
        x = [[self.model.nodes.x[n] for n in r.path] for r in robots]
        y = [[self.model.nodes.y[n] for n in r.path] for r in robots]

        for i, l in enumerate(self.lineu):
            # updating data values
            l.set_xdata(x[i])
            l.set_ydata(y[i])

        # drawing updated values
        self.fig.canvas.draw()
        self.fig.canvas.flush_events()
        save_full_path = "/home/piotr/mori_ws/src/mr_guidance/mrpp_dsl/Data/Figs/Tasks/iter-"
        plt.savefig(save_full_path + str(t) + ".svg", format="svg", dpi=1200)
        time.sleep(0.1)

    def add_goal(self, goal, r, i):
        shif = 0.15
        self.ax.plot(goal.x, goal.y, marker='p', markersize=7,
                     markeredgecolor=self.colors(r), markerfacecolor=self.colors(r))
        self.ax.text(
            goal.x+shif, goal.y+shif, "r"+str(r + 1)+"g" + str(i),
            {'fontsize': 10, 'fontweight': 'normal', 'horizontalalignment': 'center', 'fontname': 'serif'})


if __name__ == '__main__':
    from config import Config
    from create_model import CreateModel
    settings = Config()
    model = CreateModel(settings)
    plotter = Plotter(model)
    plt.show()
