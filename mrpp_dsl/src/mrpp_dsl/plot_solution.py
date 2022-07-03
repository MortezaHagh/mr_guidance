import matplotlib.pyplot as plt


def plot_solution(paths, ax):
    colors = plt.cm.get_cmap('rainbow', len(paths))
    for i, p in enumerate(paths):
        ax.plot(p.x, p.y, color=colors(i), linewidth=1)
        ax.plot(p.x, p.y, 'o', markersize=4,
                markeredgecolor=colors(i), markerfacecolor=colors(i))
