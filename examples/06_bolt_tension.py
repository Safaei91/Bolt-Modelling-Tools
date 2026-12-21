"""
Example 6 - Bolts in pure tension (Fig. 23). Needs Abaqus.

    python 06_bolt_tension.py                 M20 HV and M20 HR
    python 06_bolt_tension.py M16 HV M24 HR   any pairs of size and type

If data/bolt_<size>_<type>.csv exists (elongation [mm], force [N]), it is plotted as well.
"""
import sys
from pathlib import Path

from hsbolt import calibrated as cal
from hsbolt.abaqus import failure_initiation, run_bolt
from hsbolt.plotting import plot_curves
from hsbolt.testdata import read_curve, zero_curve

MESH_SIZE = 1.0      # nut, free thread and the shank below the head
COARSE_SIZE = 2.0    # all other parts
N_CPUS = 4
DATA = Path(__file__).resolve().parent.parent / "data"

args = sys.argv[1:] or ["M20", "HV", "M20", "HR"]
curves = []
for i, (size, bolt_type) in enumerate(zip(args[::2], args[1::2])):
    color = ("black", "gray")[i % 2]
    link = cal.thread_link(size, bolt_type)
    res = run_bolt(cal.BOLTS[(size, bolt_type)], cal.material("10.9", MESH_SIZE), link, MESH_SIZE, delta=8.0,
                   job_name="ex06_%s_%s" % (size, bolt_type), n_cpus=N_CPUS,
                   zones={"coarse_size": COARSE_SIZE, "coarse_mat": cal.material("10.9", COARSE_SIZE)},
                   stabilize={"magnitude": 2e-4, "adaptive": None}, damage_viscosity=1e-4,
                   stall_attempts=200, stop_at_drop=True)
    delta_f, mode, _ = failure_initiation(res, link)
    print("%s %s: peak force %.1f kN, %s at %.2f mm" % (size, bolt_type, res["force"].max() / 1e3, mode, delta_f))
    curves.append((res["deformation"], res["force"] / 1e3, "%s %s Sim." % (size, bolt_type),
                   {"color": color, "linestyle": "--"}))
    test = DATA / ("bolt_%s_%s.csv" % (size, bolt_type))
    if test.exists():
        disp, force, _ = zero_curve(*read_curve(test))
        curves.append((disp, force / 1e3, "%s %s Exp." % (size, bolt_type), {"color": color}))

plot_curves(curves, r"Deformation, $\Delta$ (mm)", r"Force, $F$ (kN)", filename="06_bolt_tension.pdf")
