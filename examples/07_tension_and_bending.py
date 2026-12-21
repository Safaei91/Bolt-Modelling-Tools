"""
Example 7 - Bolts under tension and bending (Section 6, Fig. 24 to 27). Needs Abaqus.

    python 07_tension_and_bending.py          all bolts, which takes days
    python 07_tension_and_bending.py M20 HR   one bolt

Elongation and rotation are imposed together, at the head or at the nut. The lever arms
follow the failure modes of a T-stub, see calibrated.lever_arms().

Every finished analysis writes 07_<size>_<type>_<end>_<case>.csv with the complete history
and adds a row to 07_summary.csv. Analyses found in the summary are skipped, so the script
can be stopped and started again.
"""
import csv
import os
import sys
from concurrent.futures import ThreadPoolExecutor, as_completed

import numpy as np

from hsbolt import calibrated as cal
from hsbolt.abaqus import failure_initiation, run_bolt

MESH_SIZE = 1.0      # nut, free thread and the shank below the head
COARSE_SIZE = 2.0    # all other parts
DELTA = 8.0          # imposed elongation [mm], enough to break nearly every bolt
N_CPUS = 4           # per analysis
N_PARALLEL = 1       # analyses at the same time; each one needs several GB of memory
SUMMARY = "07_summary.csv"
FIELDS = ["size", "type", "end", "case", "a_mm", "F_max_kN", "delta_at_F_max_mm", "M_max_kNm",
          "delta_failure_mm", "mode", "y_failure_from_nut_mm"]

bolts = [tuple(sys.argv[1:])] if len(sys.argv) == 3 else list(cal.BOLTS)


def run(job):
    size, bolt_type, end, case, a = job
    return run_bolt(cal.BOLTS[(size, bolt_type)], cal.material("10.9", MESH_SIZE),
                    cal.thread_link(size, bolt_type), MESH_SIZE,
                    delta=DELTA, theta=0.0 if a is None else DELTA / a, load_at=end,
                    job_name="ex07_%s_%s_%s_%s" % (size, bolt_type, end, case.replace(" ", "")),
                    zones={"coarse_size": COARSE_SIZE, "coarse_mat": cal.material("10.9", COARSE_SIZE)},
                    # damping and viscosity are needed to follow the force drop, see run_bolt()
                    stabilize={"magnitude": 2e-4, "adaptive": None}, damage_viscosity=1e-4,
                    stall_attempts=200, stop_at_drop=True, n_cpus=N_CPUS)


def save(job, res):
    size, bolt_type, end, case, a = job
    table = np.column_stack([res["deformation"], res["force"] / 1e3, np.abs(res["moment"]) / 1e6,
                             np.abs(res["rotation"]), res["link_force"] / 1e3, res["link_elongation"]])
    np.savetxt("07_%s_%s_%s_%s.csv" % (size, bolt_type, end, case.replace(" ", "")), table, delimiter=",",
               fmt="%.6g", comments="",
               header="delta_mm,N_kN,M_kNm,theta_rad,link_force_kN,link_elongation_mm")

    g = cal.BOLTS[(size, bolt_type)]
    delta_f, mode, position = failure_initiation(res, cal.thread_link(size, bolt_type))
    i = int(np.argmax(res["force"]))
    row = [size, bolt_type, end, case, "" if a is None else round(a, 2), round(res["force"][i] / 1e3, 1),
           round(res["deformation"][i], 3), round(np.abs(res["moment"]).max() / 1e6, 4), round(delta_f, 3), mode,
           "" if position is None else round(position[1] - g["L_r"] - g["t_n"], 2)]
    with open(SUMMARY, "a", newline="") as f:
        csv.writer(f).writerow(row)
    print("%s %s, load at %s, %s: %.1f kN, %s at %.2f mm" % (size, bolt_type, end, case, row[5], mode, delta_f),
          flush=True)


if os.path.exists(SUMMARY):
    with open(SUMMARY) as f:
        done = {(r["size"], r["type"], r["end"], r["case"]) for r in csv.DictReader(f)}
else:
    done = set()
    with open(SUMMARY, "w", newline="") as f:
        csv.writer(f).writerow(FIELDS)

jobs = [(size, bolt_type, end, case, a)
        for size, bolt_type in bolts
        for end in ("head", "nut")
        for case, a in cal.lever_arms(size, bolt_type).items()
        if (size, bolt_type, end, case) not in done]

with ThreadPoolExecutor(max_workers=N_PARALLEL) as pool:
    futures = {pool.submit(run, job): job for job in jobs}
    for future in as_completed(futures):
        save(futures[future], future.result())
