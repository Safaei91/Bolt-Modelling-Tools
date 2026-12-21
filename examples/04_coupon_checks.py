"""
Example 4 - Checks of the coupon models. Needs Abaqus.

    a) the reduced model against the complete specimen, with fracture (Fig. 17b, c)
    b) the notched specimens BMN1 and BMN2 (Fig. 16b)

The test curves of the notched specimens are not part of the repository. To compare with
your own, put them in data/coupon_BMN1.csv and data/coupon_BMN2.csv (elongation in mm,
force in N).
"""
from pathlib import Path

import numpy as np

from hsbolt import calibrated as cal
from hsbolt.abaqus import run_coupon
from hsbolt.fracture import exact_reference_strain
from hsbolt.plotting import plot_curves
from hsbolt.testdata import read_curve

MESH_SIZE = 1.0      # the paper uses 0.25 and 0.75 mm for the notched specimens
N_CPUS = 4
VISCOSITY = 2e-5
DATA = Path(__file__).resolve().parent.parent / "data"
mat = cal.material("10.9", MESH_SIZE)

# a) reduced against complete
response, history = [], []
for kind, style in (("complete", {"color": "black"}), ("reduced", {"color": "gray", "linestyle": "--"})):
    geometry = dict(cal.COUPONS["BM"], type=kind)
    res = run_coupon(geometry, mat, MESH_SIZE, 0.16, job_name="ex04_%s" % kind, damage=True, n_cpus=N_CPUS,
                     imperfection=cal.coupon_imperfection(geometry) if kind == "reduced" else None,
                     fe_area=True, damage_viscosity=VISCOSITY)
    response.append((res["eng_strain"], res["eng_stress"], kind.capitalize(), style))

    # history of the critical element until its strain stops growing
    last = int(np.nanargmax(np.nanmax(res["peeq"], axis=1)))
    crit = exact_reference_strain(res["gauge_elongation"], res["peeq"], res["triax"], res["gauge_elongation"][last])
    history.append((crit["peeq"], crit["triax"], kind.capitalize(), style))

plot_curves(response, r"Engineering strain, $\varepsilon$", r"Engineering stress, $\sigma$ (MPa)",
            filename="04_complete_reduced.pdf", show=False)
plot_curves(history, r"Equivalent plastic strain, $\varepsilon_p$", r"Stress triaxiality, $T$",
            filename="04_triaxiality.pdf", show=False)

# b) notched specimens
curves = []
for name, color in (("BMN1", "black"), ("BMN2", "gray")):
    geometry = dict(cal.COUPONS[name], type="notched")
    res = run_coupon(geometry, mat, MESH_SIZE, 1.2 / geometry["L_g"], job_name="ex04_%s" % name,
                     damage=True, n_cpus=N_CPUS, damage_viscosity=VISCOSITY)
    curves.append((res["gauge_elongation"], res["force"] / 1e3, "%s Sim." % name,
                   {"color": color, "linestyle": "--"}))
    test = DATA / ("coupon_%s.csv" % name)
    if test.exists():
        disp, force = read_curve(test)
        curves.append((disp, force / 1e3, "%s Exp." % name, {"color": color}))
    print("%s: peak force %.1f kN" % (name, res["force"].max() / 1e3))
plot_curves(curves, r"Elongation, $\Delta$ (mm)", r"Force, $F$ (kN)", filename="04_notched.pdf", show=False)
