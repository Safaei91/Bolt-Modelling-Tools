"""Common style for the figures of the examples."""
import matplotlib.pyplot as plt


def set_style():
    plt.rcParams.update({
        "font.family": "serif",
        "font.serif": ["Times New Roman", "DejaVu Serif"],
        "mathtext.fontset": "cm",
        "font.size": 14,
        "axes.labelsize": 16,
        "xtick.labelsize": 14,
        "ytick.labelsize": 14,
        "axes.linewidth": 1.2,
        "xtick.direction": "in",
        "ytick.direction": "in",
        "xtick.major.width": 1.2,
        "ytick.major.width": 1.2,
        "xtick.major.size": 6,
        "ytick.major.size": 6,
        "axes.grid": True,
        "grid.linestyle": "--",
        "grid.linewidth": 0.5,
        "legend.fontsize": 12,
        "figure.figsize": (5, 4),
    })


def plot_curves(curves, xlabel, ylabel, filename=None, show=True, from_origin=True, legend="lower right"):
    """
    Plot a list of curves (x, y, label, style), where style is a dictionary of
    matplotlib options, e.g. {"color": "black", "linestyle": "--"}.
    A .pdf file name also writes a .jpg next to it.
    """
    set_style()
    fig, ax = plt.subplots()
    for x, y, label, style in curves:
        ax.plot(x, y, label=label, **style)
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    if from_origin:
        ax.set_xlim(left=0)
        ax.set_ylim(bottom=0)
        ax.axhline(0, color="black", linewidth=1.2)
        ax.axvline(0, color="black", linewidth=1.2)
    ax.legend(loc=legend)
    fig.tight_layout()
    if filename:
        fig.savefig(filename)
        if filename.endswith(".pdf"):
            fig.savefig(filename[:-4] + ".jpg", dpi=300)
    if show:
        plt.show()
    plt.close(fig)
    return fig
