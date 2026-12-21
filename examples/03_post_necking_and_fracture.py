"""
Example 3 - Calibration after necking and the reference strain, for one mesh size
(Sections 3.5, 3.6 and 5.1). Needs Abaqus.

    1. find the control stress for which the reduced coupon model follows the test
    2. exact reference strain from the critical element at the fracture point of the test
    3. approximate reference strain from the size of the neck, for comparison
"""
from pathlib import Path

from hsbolt import calibrated as cal
from hsbolt.abaqus import coupon_model_runner, run_coupon
from hsbolt.calibration import calibrate_post_necking
from hsbolt.fracture import exact_reference_strain, fracture_strain_round, reference_strain_approx
from hsbolt.plotting import plot_curves
from hsbolt.testdata import process_coupon, read_curve

MESH_SIZE = 1.0      # mm
N_CPUS = 2           # per analysis; three analyses run at the same time

DATA = Path(__file__).resolve().parent.parent / "data"
coupon = process_coupon(*read_curve(DATA / "coupon_BM.csv"), elastic_range=(200.0, 300.0))
test_strain, test_stress = coupon["strain_eng"], coupon["stress_eng"]
fracture_strain = coupon["fracture_strain_eng"]

geometry = dict(cal.COUPONS["BM"], type="reduced")
settings = dict(imperfection=cal.IMPERFECTION_BM, n_cpus=N_CPUS, fe_area=True)

# 1. The value of Eq. 22 is a good first guess for the control stress.
run_model = coupon_model_runner(geometry, MESH_SIZE, 1.05 * fracture_strain, job_prefix="ex03", **settings)
mat, history = calibrate_post_necking(cal.material("10.9", MESH_SIZE), test_strain, test_stress, run_model)
print("control stress: %.1f MPa (Eq. 22: %.1f MPa)" % (mat["sc"], cal.control_stress(MESH_SIZE)))

# 2. One more run with the final material
res = run_coupon(geometry, mat, MESH_SIZE, 1.05 * fracture_strain, job_name="ex03_final", **settings)
exact = exact_reference_strain(res["gauge_elongation"], res["peeq"], res["triax"],
                               target_disp=fracture_strain * geometry["L_g"])
print("reference strain, exact: %.3f (Eq. 23: %.3f)" % (exact["eps_ref"], cal.reference_strain(MESH_SIZE)))

# 3. Here the neck of the model stands in for the broken section. With a real specimen use
#    its measured diameter.
d_f = 2.0 * res["neck_radius"][exact["frame"]]
eps_f = fracture_strain_round(geometry["d_g"], d_f)
print("reference strain, approximate: %.3f (d_f = %.2f mm)"
      % (reference_strain_approx(mat["su"], mat["E"], mat["eps_u"], eps_f), d_f))

plot_curves([
    (test_strain, test_stress, "Exp.", {"color": "black"}),
    (res["eng_strain"], res["eng_stress"], "Sim.", {"color": "gray", "linestyle": "--"}),
], r"Engineering strain, $\varepsilon$", r"Engineering stress, $\sigma$ (MPa)", filename="03_post_necking.pdf")
