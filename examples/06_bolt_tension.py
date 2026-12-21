"""
Example 6 - Bolts in pure tension (Fig. 23). Needs Abaqus.

    python 06_bolt_tension.py                 M20 HV and M20 HR
    python 06_bolt_tension.py M16 HV M24 HR   any pairs of size and type

The tests of data/test_data.xlsx are plotted with the models. For M30 the model has the length
of the tested bolt (105 mm), not the one of Table 2.
"""
import sys

from hsbolt import calibrated as cal
from hsbolt.abaqus import failure_initiation, run_bolt
from hsbolt.plotting import plot_curves
from hsbolt.testdata import read_test

MESH_SIZE = 1.0      # nut, free thread and the shank below the head
COARSE_SIZE = 2.0    # all other parts
N_CPUS = 4

TESTS = {"M16 HR": ("37", "38"), "M16 HV": ("50", "49"), "M20 HR": ("109b", "110b"), "M20 HV": ("122", "121"),
         "M24 HR": ("1",), "M24 HV": ("1",), "M27 HV": ("B1", "B3"), "M30 HV": ("0.3_1t", "0.3_5t")}

args = sys.argv[1:] or ["M20", "HV", "M20", "HR"]
curves = []
for i, (size, bolt_type) in enumerate(zip(args[::2], args[1::2])):
    color = ("black", "gray")[i % 2]
    link = cal.thread_link(size, bolt_type)
    res = run_bolt(cal.TESTED_BOLTS[(size, bolt_type)], cal.material("10.9", MESH_SIZE), link, MESH_SIZE, delta=8.0,
                   job_name="ex06_%s_%s" % (size, bolt_type), n_cpus=N_CPUS,
                   zones={"coarse_size": COARSE_SIZE, "coarse_mat": cal.material("10.9", COARSE_SIZE)},
                   stabilize={"magnitude": 2e-4, "adaptive": None}, damage_viscosity=1e-4,
                   stall_attempts=200, stop_at_drop=True)
    delta_f, mode, _ = failure_initiation(res, link)
    print("%s %s: peak force %.1f kN, %s at %.2f mm" % (size, bolt_type, res["force"].max() / 1e3, mode, delta_f))
    curves.append((res["deformation"], res["force"] / 1e3, "%s %s Sim." % (size, bolt_type),
                   {"color": color, "linestyle": "--"}))
    name = "%s %s" % (size, bolt_type)
    for j, test in enumerate(TESTS[name]):
        disp, force = read_test(name, test)
        curves.append((disp, force / 1e3, name + " Exp." if j == 0 else None, {"color": color}))

plot_curves(curves, r"Deformation, $\Delta$ (mm)", r"Force, $F$ (kN)", filename="06_bolt_tension.pdf")
