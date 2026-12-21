"""
Geometric imperfection that starts necking in reduced coupon models (Section 3.3).

A perfectly uniform gauge length with symmetric boundaries never necks, so the
section is made slightly smaller at mid-length.
"""
import numpy as np


def imperfect_radius(x, d_g, delta_imp, L_neck):
    r"""
    Eq. 11: section radius at a distance x from the center of the necked region.

              |                         |   ---
              |                         |    |
               \                       /     |
          x = 0  |<------ d_g ------>|       |  L_neck    (strongly exaggerated)
               /                       \     |
              |                         |    |
              |                         |   ---

    The radius is d_g/2 at x = 0 and grows smoothly to (d_g + delta_imp)/2 at
    |x| = L_neck/2, with zero slope at both ends. It is constant further out.
    """
    s = np.clip(np.abs(np.asarray(x, dtype=float)) / L_neck, 0.0, 0.5)
    return 6.0 * delta_imp * s**2 - 8.0 * delta_imp * s**3 + 0.5 * d_g


def imperfection_triaxiality(d_g, delta_imp, L_neck):
    """
    Eq. 14: stress triaxiality at the center of the section caused by the
    imperfection. It should stay very close to 1/3, otherwise the imperfection
    is too large and disturbs the response before necking.
    """
    r = 0.5 * d_g
    return 1.0 / 3.0 + np.sqrt(2.0) * np.log(1.0 + 6.0 * r * delta_imp / L_neck**2)
