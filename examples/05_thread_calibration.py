"""
Example 5 - Calibration of the threads of an HV bolt (Section 5.1, Fig. 14b and 18).
Needs Abaqus.

    python 05_thread_calibration.py M24                 the test of the paper
    python 05_thread_calibration.py M24 my_test.csv     your own test

Your file needs two columns, the elongation between head and nut [mm] and the force [N]. Let it
end where the threads slip; the last point becomes Ff and Delta_f.

For another bolt add its geometry to calibrated.BOLTS first.
"""
import sys

import numpy as np

from hsbolt import calibrated as cal
from hsbolt.abaqus import run_bolt
from hsbolt.calibration import calibrate_thread, isolate_thread_response
from hsbolt.material import thread_force
from hsbolt.plotting import plot_curves
from hsbolt.testdata import read_curve, read_test, zero_curve

MESH_SIZE = 1.0
N_CPUS = 4

# Calibration test of each size and the force [N] at which its threads slip. The curves of
# M27 and M30 end there.
TESTS = {"M16": ("50", 134.1e3), "M20": ("122", 251.5e3), "M24": ("1", 329.1e3),
         "M27": ("B1", None), "M30": ("0.3_1t", None)}

if len(sys.argv) not in (2, 3):
    sys.exit(__doc__)
size = sys.argv[1]
if len(sys.argv) == 3:
    disp, force, _ = zero_curve(*read_curve(sys.argv[2]))
else:
    test, slip_force = TESTS[size]
    disp, force = read_test("%s HV" % size, test)
    if slip_force:
        peak = int(np.argmax(force))
        end = peak + int(np.argmax(force[peak:] <= slip_force + 100.0)) + 1
        disp, force = disp[:end], force[:end]

# Bolt with rigid threads, loaded a little further than the peak of the test
body = run_bolt(cal.TESTED_BOLTS[(size, "HV")], cal.material("10.9", MESH_SIZE), {"type": "rigid"}, MESH_SIZE,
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
