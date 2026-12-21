"""
Example 1 - The two laws of the paper with their calibrated values. No Abaqus needed.

    Eq. 8    stress-strain curve of 10.9 steel for three mesh sizes
    Eq. 20   force-deformation curve of the threads of HV bolts
"""
import numpy as np

from hsbolt import calibrated as cal
from hsbolt.material import considere_b, equivalent_stress, thread_force
from hsbolt.plotting import plot_curves

curves = []
for l_c, style in ((0.25, "-"), (1.0, "--"), (1.5, ":")):
    mat = cal.material("10.9", l_c)
    strain = np.linspace(0.0, 0.8, 2000)
    curves.append((strain, equivalent_stress(strain, mat), r"$l_c$ = %.2f mm" % l_c,
                   {"color": "black", "linestyle": style}))
    print("l_c = %.2f mm: sc = %.1f MPa, eps_ref = %.3f, b3 = %.2f"
          % (l_c, mat["sc"], mat["eps_ref"], considere_b(mat["su"], mat["eps_u"], mat["sc"], mat["eps_c"])))
plot_curves(curves, r"Equivalent strain, $\varepsilon_e$", r"Equivalent stress, $\sigma_e$ (MPa)",
            filename="01_stress_strain.pdf")

curves = []
for size, color, style in (("M16", "black", "-"), ("M20", "gray", "-"), ("M24", "black", "--"),
                           ("M27", "gray", "--"), ("M30", "black", ":")):
    link = cal.thread_link(size, "HV")
    disp = np.linspace(0.0, 4.6, 2000)
    curves.append((disp, thread_force(disp, link, include_damage=True) / 1e3, size,
                   {"color": color, "linestyle": style}))
plot_curves(curves, r"Deformation, $\Delta$ (mm)", r"Force, $F$ (kN)", filename="01_threads.pdf",
            legend="center right")
