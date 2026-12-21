"""
Example 5 - Calibration of the threads of an HV bolt (Section 5.1, Fig. 14b and 18).
Needs Abaqus and a bolt test.

The curve is read from a csv file with two columns, the elongation between head and nut [mm]
and the force [N]. The tests of the paper are in data/test_data.xlsx. Copy the two columns of a
test, change the force from kN to N and stop where the threads strip:

    python 05_thread_calibration.py M24 ../data/bolt_M24_HV.csv

For another bolt add its geometry to calibrated.BOLTS first.
"""
import sys

import numpy as np

from hsbolt import calibrated as cal
from hsbolt.abaqus import run_bolt
from hsbolt.calibration import calibrate_thread, isolate_thread_response
from hsbolt.material import thread_force
from hsbolt.plotting import plot_curves
from hsbolt.testdata import read_curve, zero_curve

MESH_SIZE = 1.0
N_CPUS = 4

if len(sys.argv) != 3:
    sys.exit(__doc__)
size, test_file = sys.argv[1:]
disp, force, _ = zero_curve(*read_curve(test_file))

# Bolt with rigid threads, loaded a little further than the peak of the test
body = run_bolt(cal.BOLTS[(size, "HV")], cal.material("10.9", MESH_SIZE), {"type": "rigid"}, MESH_SIZE,
                delta=1.5 * disp[np.argmax(force)], job_name="ex05_%s_rigid" % size, n_cpus=N_CPUS)

# What is left of the test deformation belongs to the threads
disp_thread = isolate_thread_response(disp, force, body["deformation"], body["force"])
thread, error = calibrate_thread(disp_thread, force)

print("%s HV, calibrated and Table 4:" % size)
for key in ("K", "Fy", "Fu", "Delta_u", "Ff", "Delta_f", "b1", "b2", "n2"):
    known = cal.THREADS[size][key] if size in cal.THREADS else float("nan")
    print("  %-8s %10.4g %10.4g" % (key, thread[key], known))
print("error = %.5f" % error)

d = np.linspace(0.0, thread["Delta_f"], 500)
plot_curves([
    (disp, force / 1e3, "Total (Exp.)", {"color": "black"}),
    (body["deformation"], body["force"] / 1e3, "Head+Shank+Nut", {"color": "gray"}),
    (disp_thread, force / 1e3, "Thread", {"color": "gray", "linestyle": "--"}),
    (d, thread_force(d, thread) / 1e3, "Eq. 20", {"color": "black", "linestyle": ":"}),
], r"Deformation, $\Delta$ (mm)", r"Force, $F$ (kN)", filename="05_threads_%s.pdf" % size)
