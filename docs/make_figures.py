"""
Draws the sketches of the README with the functions of the package.

    python docs/make_figures.py
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import FancyBboxPatch, Rectangle

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from hsbolt.material import considere_b2, equivalent_stress, thread_force      # noqa: E402

OUT = Path(__file__).resolve().parent / "figures"
OUT.mkdir(exist_ok=True)
plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"],
                     "mathtext.fontset": "cm", "font.size": 12})


def save(fig, name):
    fig.tight_layout()
    fig.savefig(OUT / name, dpi=150)
    plt.close(fig)


def point(ax, x, y, text, dx, dy, ha="left"):
    ax.plot(x, y, "o", color="black", ms=6, mfc="white", zorder=5)
    ax.text(x + dx, y + dy, text, ha=ha, va="center")


def laws():
    """Stress-strain law of the steel and force-deformation law of the threads, not to scale."""
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(11, 4.2))

    mat = {"E": 25.0, "sy_max": 1.0, "sy_min": 0.9, "eps_yp": 0.14, "b1": 40.0,
           "su": 1.5, "eps_u": 0.35, "n2": 0.8, "eps_c": 0.95, "sc": 1.95}
    mat["b2"] = considere_b2(mat["su"], mat["sy_min"], mat["eps_u"], mat["eps_yp"], mat["n2"])
    e = np.linspace(0.0, 1.02, 2000)
    ax.plot(e, equivalent_stress(e, mat), "k", lw=2)
    point(ax, 0.04, 1.0, r"$(\varepsilon_y, \sigma_y)$", -0.02, 0.14)
    point(ax, mat["eps_yp"], mat["sy_min"], r"$(\varepsilon_{yp}, \sigma_{yp})$", 0.02, -0.12)
    point(ax, mat["eps_u"], mat["su"], r"necking $(\varepsilon_u, \sigma_u)$", 0.02, -0.14)
    point(ax, mat["eps_c"], mat["sc"], r"control point $(\varepsilon_c, \sigma_c)$", 0.05, 0.16, "right")
    for x0, x1, text in ((0.04, 0.14, "$b_1$"), (0.14, 0.35, "$b_2, n_2$"), (0.35, 0.95, "$b_3$")):
        ax.annotate("", (x0, 0.3), (x1, 0.3), arrowprops=dict(arrowstyle="<->", color="gray"))
        ax.text(0.5 * (x0 + x1), 0.34, text, ha="center", va="bottom", color="dimgray")
    ax.set(xlim=(0, 1.08), ylim=(0, 2.3), xticks=[], yticks=[],
           xlabel=r"Equivalent strain, $\varepsilon_e$", ylabel=r"Equivalent stress, $\sigma_e$")
    ax.set_title("Steel (Eq. 8)", fontsize=12)

    t = {"K": 400.0, "Fy": 160.0, "Fu": 265.0, "Delta_u": 1.3, "Ff": 190.0, "Delta_f": 2.0, "b1": 2.2,
         "b2": 2.0, "n2": 1.0}
    d = np.linspace(0.0, 2.05, 2000)
    bx.plot(d, thread_force(d, t, include_damage=True), "k", lw=2)
    point(bx, t["Fy"] / t["K"], t["Fy"], r"$(\Delta_y, F_y)$", 0.07, -8)
    point(bx, t["Delta_u"], t["Fu"], r"$(\Delta_u, F_u)$", 0.0, 20, "center")
    point(bx, t["Delta_f"], t["Ff"], r"$(\Delta_f, F_f)$", 0.06, 6)
    bx.text(0.25, 70, r"$K$")
    bx.text(0.75, 195, r"$b_1$", color="dimgray")
    bx.text(1.45, 205, r"$b_2, n_2$", color="dimgray")
    bx.set(xlim=(0, 2.6), ylim=(0, 320), xticks=[], yticks=[],
           xlabel=r"Deformation of the threads, $\Delta$", ylabel=r"Force, $F$")
    bx.set_title("Threads of HV bolts (Eq. 20)", fontsize=12)
    save(fig, "laws.png")


def workflow():
    """The two calibrations and the function that does each step."""
    material = [
        ("Coupon test", "testdata.process_coupon"),
        ("Stress-strain law up to necking", "calibration.calibrate_pre_necking"),
        ("Control stress after necking", "calibration.calibrate_post_necking"),
        ("Reference strain for fracture", "fracture.exact_reference_strain"),
    ]
    threads = [
        ("Bolt test", "testdata.zero_curve"),
        ("Bolt model with rigid threads", "abaqus.run_bolt"),
        ("Deformation of the threads", "calibration.isolate_thread_response"),
        ("Law of the threads", "calibration.calibrate_thread"),
    ]
    fig, ax = plt.subplots(figsize=(10, 6))
    ax.axis("off")

    def box(x, y, w, text, code):
        ax.add_patch(FancyBboxPatch((x - w / 2, y - 0.05), w, 0.10, boxstyle="round,pad=0.01",
                                    fc="#f2f2f2", ec="black"))
        ax.text(x, y + 0.02, text, ha="center", va="center", fontsize=12)
        ax.text(x, y - 0.03, code, ha="center", va="center", fontsize=9, family="monospace", color="dimgray")

    arrow = dict(arrowstyle="->", color="black")
    for x, title, steps in ((0.25, "Material", material), (0.75, "Threads", threads)):
        ax.text(x, 1.0, title, ha="center", va="center", fontsize=13, weight="bold")
        for i, (text, code) in enumerate(steps):
            y = 0.9 - 0.19 * i
            box(x, y, 0.40, text, code)
            if i:
                ax.annotate("", (x, y + 0.06), (x, y + 0.13), arrowprops=arrow)
        ax.annotate("", (0.5 + 0.6 * (x - 0.5), 0.115), (x, 0.27), arrowprops=arrow)
    ax.annotate("", (0.54, 0.69), (0.46, 0.35), arrowprops=dict(arrowstyle="->", color="gray", ls="--"))
    box(0.5, 0.05, 0.52, "Bolt model under tension and bending", "abaqus.run_bolt")
    ax.set(xlim=(0, 1), ylim=(-0.03, 1.04))
    save(fig, "workflow.png")


def bolt_model():
    """Parts of the bolt model, the Zonal mesh and the lever arm."""
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(11, 4.4), gridspec_kw={"width_ratios": [1.5, 1]})
    dark, light = "#a6a6a6", "#e6e6e6"

    # M20 HV to scale, lying on its side with the nut on the left
    L_r, t_n, L_t, L_s, t_h = 13.1, 16.2, 9.3, 70.7, 13.4
    y = np.cumsum([0.0, L_r, t_n, L_t, L_s, t_h])
    parts = [(y[0], L_r, 17.66, light), (y[1], t_n + L_t, 17.66, dark), (y[3], L_s - 20.0, 20.0, light),
             (y[4] - 20.0, 20.0, 20.0, dark), (y[4], t_h, 31.8, light)]
    for x0, w, d, color in parts:
        ax.add_patch(Rectangle((x0, -d / 2), w, d, fc=color, ec="black", lw=1))
    for y0 in (8.83, -15.9):
        ax.add_patch(Rectangle((y[1], y0), t_n, 7.07, fc=light, ec="black", lw=1, hatch="//"))
    middle = y[1] + t_n / 2
    ax.plot([middle - 2, middle + 2], [0, 0], "o-k", ms=5, lw=2)
    for x0 in (y[2], y[4]):
        ax.plot(x0, 0, "o", ms=8, mfc="white", mec="black", zorder=5)
    line = dict(arrowstyle="-")
    ax.annotate("thread link", (middle, 0), (middle - 7, -24), ha="center", arrowprops=line)
    ax.annotate("reference point\n(nut)", (y[2], 0), (y[2] + 16, 22), ha="center", arrowprops=line)
    ax.annotate("reference point\n(head)", (y[4], 0), (y[4] - 14, 22), ha="center", arrowprops=line)
    ax.text(middle, 18.5, "nut", ha="center")
    ax.text(y[4] + t_h / 2, 18.5, "head", ha="center")
    for x0, color, text in ((48, dark, "fine mesh"), (83, light, "coarse mesh")):
        ax.add_patch(Rectangle((x0, -25), 5, 4, fc=color, ec="black"))
        ax.text(x0 + 7, -23, text, va="center")
    ax.set(xlim=(-3, 127), ylim=(-30, 36), aspect="equal")
    ax.set_title("Bolt model with the Zonal mesh", fontsize=12)
    ax.axis("off")

    a, theta = 4.0, np.radians(14)
    bx.plot([0, 6.0], [0, 0], color="lightgray", lw=6, solid_capstyle="round")
    bx.plot([0, 6.0 * np.cos(theta)], [0, 6.0 * np.sin(theta)], color="dimgray", lw=6, solid_capstyle="round")
    bx.plot(0, 0, "o", ms=11, mfc="white", mec="black", zorder=5)
    bx.annotate("", (a, 0.1), (a, a * np.tan(theta) - 0.1), arrowprops=dict(arrowstyle="<->", shrinkA=0, shrinkB=0))
    bx.text(a + 0.15, 0.5 * a * np.tan(theta), r"$\Delta$", va="center", fontsize=14)
    bx.text(1.9, 0.2, r"$\theta = \Delta/a$", va="center")
    for x0 in (0, a):
        bx.plot([x0, x0], [-0.25, -0.95], color="black", lw=0.8)
    bx.annotate("", (0, -0.8), (a, -0.8), arrowprops=dict(arrowstyle="<->", shrinkA=0, shrinkB=0))
    bx.text(a / 2, -1.1, "$a$", ha="center", va="center", fontsize=14)
    bx.text(-0.2, 0.35, "yield line\nof the flange", ha="center", va="bottom")
    bx.text(a, 1.35, "bolt", ha="center")
    bx.set(xlim=(-1.5, 6.4), ylim=(-1.9, 2.6), aspect="equal")
    bx.set_title("Loading of the bolt in a T-stub", fontsize=12)
    bx.axis("off")
    save(fig, "bolt_model.png")


laws()
workflow()
bolt_model()
