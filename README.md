# Bolt-Modelling-Tools

Finite element modeling of European HR and HV high-strength steel bolts under tension and
bending, with Python and Abaqus.

This repository contains the code of the paper

> S. Safaei, A. Stratan, M. D'Aniello, R. Landolfo,
> *Modeling Procedure for European High-Strength Steel Bolts Under Tension and Bending.*

With it you can

- run a bolt model that captures both **fracture** and **thread stripping**, using calibrated
  values for M16 to M30 bolts,
- calibrate the stress-strain law and the ductile fracture of a **steel** from a tensile test,
- calibrate the behavior of the **threads** from a bolt test,
- simulate coupons, round or flat, with a small model of the gauge length only.

![Bolt model](docs/figures/bolt_model.png)

**Contents:**
[Installation](#installation) ·
[Quick start](#quick-start) ·
[How it works](#how-it-works) ·
[Repository layout](#repository-layout) ·
[Examples](#examples) ·
[Using your own tests](#using-your-own-tests) ·
[Choosing the mesh size](#choosing-the-mesh-size) ·
[Options of the bolt model](#options-of-the-bolt-model) ·
[Symbols](#symbols) ·
[Paper and code](#paper-and-code) ·
[Limits](#limits-of-the-model) ·
[Troubleshooting](#troubleshooting) ·
[Data](#data) ·
[Citation](#citation)

## Installation

You need Python 3.9 or newer.

```bash
git clone https://github.com/Safaei91/Bolt-Modelling-Tools.git
cd Bolt-Modelling-Tools
pip install -e .
```

Keep the `-e`. The Abaqus scripts are read from the cloned folder.

To check the installation:

```bash
pip install pytest
python -m pytest
```

The finite element models also need **Abaqus/CAE** with the Standard solver. The scripts
were used with Abaqus 2017. They are written for Python 2.7 and Python 3, so newer releases
should work as well. The laws and the first part of the material calibration do not need
Abaqus.

| Environment variable | Meaning | Default |
|---|---|---|
| `HSBOLT_ABAQUS` | command that starts Abaqus, e.g. `abq2023` | `abaqus` |
| `HSBOLT_WORKDIR` | folder for the analyses; avoid spaces in the path | `~/hsbolt_runs` |
| `HSBOLT_REUSE` | `1`: do not repeat a finished analysis with the same input | off |

Units are **N, mm and MPa** everywhere.

## Quick start

An M20 HV bolt pulled at the nut, with the rotation that belongs to a T-stub in failure
Mode 2:

```python
from hsbolt import calibrated as cal
from hsbolt.abaqus import run_bolt, failure_initiation

size, bolt_type = "M20", "HV"
link = cal.thread_link(size, bolt_type)          # behavior of the threads
a = cal.lever_arms(size, bolt_type)["Mode 2"]    # lever arm [mm]
delta = 8.0                                      # imposed elongation [mm]

res = run_bolt(
    cal.BOLTS[(size, bolt_type)],                # geometry
    cal.material("10.9", 1.0),                   # material for a 1 mm mesh
    link,
    mesh_size=1.0,
    delta=delta, theta=delta / a, load_at="nut",
    zones={"coarse_size": 2.0, "coarse_mat": cal.material("10.9", 2.0)},
    stabilize={"magnitude": 2e-4, "adaptive": None}, damage_viscosity=1e-4,
    stall_attempts=200, stop_at_drop=True,
    job_name="M20_HV_mode2",
)

print("peak force: %.1f kN" % (res["force"].max() / 1e3))
print("failure: %.2f mm, %s" % failure_initiation(res, link)[:2])
```

`res` is a dictionary of arrays with one value per increment:

| Key | Content |
|---|---|
| `deformation`, `rotation` | elongation [mm] and rotation [rad] of the loaded end |
| `force`, `moment` | axial force [N] and bending moment [N mm] at the loaded end |
| `moment_fixed` | bending moment at the other end [N mm] |
| `link_force`, `link_elongation` | force [N] and deformation [mm] of the threads |
| `damage` | where and when the bolt is damaged first |

An analysis of this kind takes hours, depending on the bolt and the computer. For a first
try use a 2 mm mesh without `zones`.

## How it works

**Steel.** The stress-strain curve has four branches: elastic, yield plateau, hardening, and
the part after necking. All curved branches use the same saturating function (Eq. 6). The
slope at necking always satisfies the Considère criterion, so the curve has no kink there
and two parameters less to calibrate. After necking only one value is left to find, the
control stress σ_c.

**Fracture.** Damage starts when a weighted sum of the plastic strain reaches the reference
strain ε_ref. The weight grows with the stress triaxiality (Eq. 15 and 16). ε_ref can be read
from a coupon model (*exact*), or computed by hand from the broken section of the coupon
(*approximate*).

**Threads.** The thread is not modeled in detail. The threaded part is a cylinder, and a
connector between bolt and nut carries the behavior of the threads. For HV bolts it follows
Eq. 20 and can strip. For HR bolts it is linear, because these bolts break before the threads
strip.

![Laws](docs/figures/laws.png)

**Calibration.** The material comes first, because the threads are what remains when the
deformation of the rest of the bolt is subtracted from the test.

![Workflow](docs/figures/workflow.png)

## Repository layout

```
hsbolt/                 Python package
    material.py         stress-strain law, thread law, tables for Abaqus
    fracture.py         triaxiality, damage, exact and approximate reference strain
    imperfection.py     imperfection of the reduced coupon models
    calibration.py      calibration of the steel and of the threads
    calibrated.py       geometry and calibrated values (Tables 1-4, Eq. 22-24)
    testdata.py         reading and cleaning of test curves
    abaqus.py           starts Abaqus and reads the results
    plotting.py         figure style
abaqus_scripts/         scripts that run inside Abaqus, called by hsbolt/abaqus.py
    coupon_model.py     round, notched and flat coupons
    bolt_model.py       bolt, nut and thread link
    odb_status.py       progress of a running bolt analysis
examples/               one script per step of the paper
data/                   bolt and coupon tests (Excel) and the curve of coupon BM (csv)
tests/                  checks of the equations and the stored values
docs/                   sketches of this page
legacy/                 first version of the scripts, kept for reference
```

## Examples

Run them from the `examples` folder. Figures and tables are written there.

| Script | Abaqus | What it does |
|---|:-:|---|
| `01_material_laws.py` | no | plots the steel and thread laws with the calibrated values |
| `02_pre_necking_calibration.py` | no | fits the stress-strain law up to necking |
| `03_post_necking_and_fracture.py` | yes | control stress and reference strain for one mesh size |
| `04_coupon_checks.py` | yes | reduced against complete coupon, notched coupons against the tests |
| `05_thread_calibration.py` | yes | thread law from a bolt test |
| `06_bolt_tension.py` | yes | bolts in pure tension against the tests |
| `07_tension_and_bending.py` | yes | all bolts under tension and bending |
| `08_mesh_laws.py` | yes | control stress and reference strain against the mesh size |
| `09_imperfection.py` | yes | imperfection needed by the reduced coupon model |
| `10_bolt_mesh_study.py` | yes | mesh sensitivity of the bolt, Zonal and uniform mesh |

Examples 07 to 09 are long. They save every result at once, and continue where they stopped
when started again.

## Using your own tests

**A new steel**

1. Save the engineering curve as a file with two columns, strain [-] and stress [MPa], up to
   fracture. Header lines are ignored.
2. Fit the part up to necking. Set `yield_plateau=True` for mild steel.

   ```python
   from hsbolt.testdata import read_curve, process_coupon
   from hsbolt.calibration import calibrate_pre_necking

   coupon = process_coupon(*read_curve("my_coupon.csv"), elastic_range=(200.0, 300.0))
   mat, error = calibrate_pre_necking(coupon, yield_plateau=False)
   ```

   `elastic_range` holds two stresses on the straight part of the curve. Plot the result
   before you go on; the yield point is the usual source of trouble.
3. Follow example 03 with your geometry and mesh size to get `sc` and `eps_ref`. Repeat it for
   other mesh sizes (example 08) if you want a law instead of single values.

   The reduced model needs an imperfection to neck. `cal.coupon_imperfection(geometry)` gives it
   from Eq. 24, for parallel lengths of 3.1 to 5.6 times the largest dimension of the section.
   The control stress is sensitive to this value. Outside the range find it with example 09, or
   use the complete specimen (`type="complete"`), which needs no imperfection. Coupon BM is
   outside the range and has its own value, `cal.IMPERFECTION_BM`.

**Reference strain without a model**

```python
from hsbolt.fracture import fracture_strain_flat, reference_strain_approx, K_FLAT

# flat coupon of 20 x 12 mm; the broken section is 35 % of the initial one
eps_f = fracture_strain_flat(1 / 0.35, d_min=12.0, d_max=20.0)
eps_ref = reference_strain_approx(mat["su"], mat["E"], mat["eps_u"], eps_f, k=K_FLAT)
```

This is the value for a very fine mesh. A coarser mesh needs a smaller one, see below. For
round bars use `fracture_strain_round` and the default `k`.

**A new bolt**

1. Add the geometry to `BOLTS` in `calibrated.py`, or pass a dictionary with the same keys.
2. For an HV bolt, run example 05 with your force-deformation curve
   (`python 05_thread_calibration.py M24 my_test.csv`). The elongation should be
   measured between head and nut; the stroke of the machine contains other deformations.
3. For an HR bolt only the stiffness is needed: isolate the thread response in the same way
   and use `calibration.thread_stiffness`.

## Choosing the mesh size

The control stress and the reference strain depend on the element size, so always take the
material that belongs to your mesh: `cal.material("10.9", l_c)`.

| Steel | σ_c0 [MPa] | ε_ref, very fine mesh | ε_ref, 1 mm mesh | Mesh sizes of the calibration |
|---|---|---|---|---|
| 10.9 | 1201.1 | 2.614 | 1.708 | 0.1 to 2.0 mm |
| S355 | 702.0 | 2.653 | 2.141 | 0.5 to 2.0 mm |
| S460 | 870.4 | 3.013 | 2.329 | 0.5 to 2.0 mm |

- The laws were found with **C3D8R** elements and must not be used with others.
- They are written in terms of l_c / d, where d is the smallest dimension of the section. By
  default d is the section of the calibrated coupon, which is how the bolts of the paper were
  analyzed. To scale with another section, pass it: `cal.material("10.9", l_c, d=17.66)`.
- About 1/20 of the shank diameter is a good size for the critical zones of a bolt.
- With the **Zonal mesh** only the nut region, the free thread and the shank below the head
  are fine. The rest is coarse and gets the material of its own mesh size. The response is
  the same as with a uniform mesh, for much less time.

## Options of the bolt model

The most useful arguments of `run_bolt`:

| Argument | Meaning |
|---|---|
| `delta`, `theta`, `load_at` | elongation and rotation, imposed together at `"head"` or `"nut"` |
| `zones` | Zonal mesh; leave it out for a uniform mesh |
| `stabilize`, `damage_viscosity` | needed to follow the force drop after failure |
| `stop_at_drop`, `stop_at_initiation` | end the analysis at the force drop or at the first damage |
| `washers` | elastic washers below head and nut |
| `u_f` | displacement over which a damaged element loses its strength, 0.001 to 0.01 mm |
| `n_cpus`, `keep_odb`, `save_cae` | processors, keep the output database, save the model |

Prefer the constant damping `{"magnitude": 2e-4, "adaptive": None}` over `stabilize=True`. The
adaptive scheme of Abaqus can raise the peak force.

Lever arms from `cal.lever_arms(size, bolt_type)`:

| Case | a | Meaning |
|---|---|---|
| Mode 3 | - | pure tension |
| Mode 2 | 1.2 d_0 | yield line at the edge distance of Eurocode 3 |
| Mode 1 | 0.5 d_h | yield line at the edge of the bolt head |
| Severe | 0.5 d_s | yield line at the edge of the shank |

## Symbols

| Paper | Code | Meaning |
|---|---|---|
| E | `E` | Young's modulus |
| σ_y, σ_yp | `sy_max`, `sy_min` | yield stress, stress of the yield plateau |
| ε_yp | `eps_yp` | end of the yield plateau |
| σ_u, ε_u | `su`, `eps_u` | true stress and strain at necking |
| σ_c, ε_c | `sc`, `eps_c` | control point after necking, ε_c = 3 ε_u |
| b₁, b₂, b₃, n₂ | `b1`, `b2`, `b3`, `n2` | shape parameters |
| ε_ref | `eps_ref` | reference strain for fracture |
| l_c | `l_c`, `mesh_size` | characteristic mesh size |
| δ_imp, L_neck | `delta`, `L_neck` | imperfection of the reduced coupon |
| t, w | `a0`, `b0` | thickness and width of flat coupons |
| ρ | `R_f` | transition radius of the coupons |
| K, F_y, F_u, Δ_u, F_f, Δ_f | `K`, `Fy`, `Fu`, `Delta_u`, `Ff`, `Delta_f` | thread law |
| Δ, θ, a | `delta`, `theta`, `a` | elongation, rotation and lever arm |

All other dimensions of coupons and bolts have the names of Tables 1 and 2. They are drawn in
the comments of `calibrated.py`.

## Paper and code

| Paper | Code |
|---|---|
| Eq. 1, 2 | `material.eng_to_true` |
| Eq. 6, 7 | `material.saturating_curve`, `material.curve_slope` |
| Eq. 8 | `material.equivalent_stress` |
| Eq. 9, 10 (b₂, b₃) | `material.considere_b2`, `material.considere_b` |
| Eq. 11, 14 | `imperfection.imperfect_radius`, `imperfection.imperfection_triaxiality` |
| Eq. 12, 17 | `fracture.triaxiality_bridgman`, `fracture.triaxiality_after_necking` |
| Eq. 15, 16 | `fracture.fracture_locus`, `fracture.damage_index` |
| Section 3.5 | `fracture.exact_reference_strain` |
| Eq. 18, 19 | `fracture.reference_strain_approx`, `fracture.fracture_strain_round`, `fracture.fracture_strain_flat` |
| Section 4.1 | `abaqus.run_bolt`, `abaqus_scripts/bolt_model.py` |
| Eq. 20 | `material.thread_force` |
| Eq. 21 | `calibration.curve_error` |
| Section 5.1 | `calibration.py`, examples 02, 03 and 05 |
| Eq. 22, 23, 24 | `calibrated.control_stress`, `calibrated.reference_strain`, `calibrated.imperfection_value` |
| Tables 1 to 4 | `calibrated.COUPONS` and `FLAT_COUPONS`, `BOLTS`, `MATERIALS`, `THREADS` |
| Section 6 | `calibrated.lever_arms`, examples 06, 07 and 10 |

Table 1 is included for the coupons that were used in the calibration.

For grade 10.9, `b2` is 30.18 in the code and 33.95 in Table 3. The simulations were run with
the first value, which came from a free fit. The second one follows from Eq. 9. The two curves
differ by less than 1.4 MPa.

## Limits of the model

- The load is monotonic. Preload and cyclic loading are not covered.
- The thread values belong to the tested bolts: one grade (10.9), sizes M16 to M30, and the
  tested lengths. There are no HR values for M27 and M30.
- The M30 threads were calibrated on a 105 mm long bolt (`TESTED_BOLTS` in `calibrated.py`).
  Table 2 and the bending analyses use a 95 mm long bolt.
- After stripping, real HV bolts can recover some force when the threads engage again. The
  model does not reproduce this.
- Fracture depends on the triaxiality only. The effect of the Lode angle is not included.

## Troubleshooting

- **Abaqus does not start, or there is no output.** Run `abaqus information=release` in a
  terminal. If the command has another name, set `HSBOLT_ABAQUS`. The messages of each analysis
  are in `cae_log.txt` in its work folder.
- **"Cannot clean ..."** An analysis with the same name is still running, or a file of it is
  open in Abaqus/Viewer.
- **"did not complete".** Common after fracture, when no smaller increment helps. The results
  up to that point are kept and are usually all you need. If it happens before the peak, look
  at the `.msg` file.
- **The curve ends right at fracture.** Use `stabilize`, `damage_viscosity` and
  `stall_attempts=200`.
- **The reduced coupon does not neck, or necks at its end.** Check that the imperfection is
  passed, and do not stabilize the second step.
- **The solver stops on the yield plateau.** Use `stabilize_uniform=2e-4` and set `pre_strain` to
  the yield strain.

## Data

`data/test_data.xlsx` contains the tests of the paper:

| Sheet | Content |
|---|---|
| Read me | units, laboratories and what was corrected |
| Bolts | geometry and main results of 14 bolt tests, HR and HV, M16 to M30 |
| Coupons | geometry and main results of 49 coupon tests, grades 10.9, S355 and S460 |
| one sheet per bolt and per coupon label | corrected force-deformation curves with a chart |

```python
from hsbolt.testdata import read_test

disp, force = read_test("M24 HV", "1")      # sheet and test; mm and N
```

The initial slack is removed from the curves, except for the notched coupons. The deformation of the M16 to M24 bolts comes
from LVDTs between the bearing plates and does not contain the deformation of the machine.

**M27 and M30 bolts:** the measured stiffness of these tests was not reliable. The curves used
in the paper were adjusted to a stiffness estimated from the M16 to M24 bolts. The workbook
gives the adjusted and the measured deformation.

The bolts were tested at the University of Naples Federico II (M16 to M24) and the Politehnica
University of Timisoara (M27 and M30, and all coupons).

`data/coupon_BM.csv` is the engineering stress-strain curve of the first 10.9-BM coupon, as
the examples read it.

## First version

The folder `legacy` holds the scripts that were in this repository before. They are not
maintained. New work should use the package.

## Citation

If you use this code, please cite the paper above and the thesis:

> S. Safaei, *Seismic Design and Behavior of European Ductile Steel Moment Resisting Frames
> and their Components*, PhD thesis, University of Naples Federico II, 2026.

## Questions

Please open an issue in this repository for questions, errors or suggestions.

## License

MIT, see [LICENSE](LICENSE).
