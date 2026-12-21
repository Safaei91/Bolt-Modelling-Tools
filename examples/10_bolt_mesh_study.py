"""
Example 10 - Mesh sensitivity of the bolt model (Section 6.1, Fig. 21 and 22). Needs Abaqus.

    python 10_bolt_mesh_study.py HR            Zonal mesh
    python 10_bolt_mesh_study.py HV uniform    same mesh size in the whole bolt

M20 bolt under Mode 2 loading at the nut. In the Zonal mesh only the critical zones are
refined. The control stress and the reference strain follow the mesh size.
"""
import sys

import numpy as np

from hsbolt import calibrated as cal
from hsbolt.abaqus import drop_start, run_bolt
from hsbolt.plotting import plot_curves

SIZE = "M20"
MESH_SIZES = [2.0, 1.5, 1.0, 0.5]     # 0.5 mm needs a lot of time and memory
COARSE_SIZE = 2.0
DELTA = 8.0
N_CPUS = 4

bolt_type = sys.argv[1] if len(sys.argv) > 1 else "HR"
uniform = "uniform" in sys.argv[2:]
name = "10_%s_%s_%s" % (SIZE, bolt_type, "uniform" if uniform else "zonal")
link = cal.thread_link(SIZE, bolt_type)
a = cal.lever_arms(SIZE, bolt_type)["Mode 2"]

curves = []
for l_c, style in zip(MESH_SIZES, (":", "-.", "--", "-")):
    zones = None if uniform else {"coarse_size": COARSE_SIZE, "coarse_mat": cal.material("10.9", COARSE_SIZE)}
    res = run_bolt(cal.BOLTS[(SIZE, bolt_type)], cal.material("10.9", l_c), link, l_c,
                   delta=DELTA, theta=DELTA / a, load_at="nut", job_name="ex%s_%.2fmm" % (name, l_c),
                   zones=zones, stabilize={"magnitude": 2e-4, "adaptive": None}, damage_viscosity=1e-4,
                   stall_attempts=200, stop_at_drop=True, n_cpus=N_CPUS)
    d, F = res["deformation"], res["force"]
    rise = slice(0, int(np.argmax(F)) + 1)
    d_10, d_40 = np.interp([0.1 * F.max(), 0.4 * F.max()], F[rise], d[rise])
    failure, _ = drop_start(d, F)
    print("l_c = %.2f mm: %d elements, stiffness %.0f kN/mm, peak %.1f kN, failure at %.2f mm"
          % (l_c, res["n_elements"], 0.3 * F.max() / (d_40 - d_10) / 1e3, F.max() / 1e3,
             d[-1] if failure is None else failure), flush=True)
    curves.append((d, F / 1e3, r"$l_c$ = %.1f mm" % l_c, {"color": "black", "linestyle": style}))

plot_curves(curves, r"Deformation, $\Delta$ (mm)", r"Force, $F$ (kN)", filename=name + ".pdf", show=False)
