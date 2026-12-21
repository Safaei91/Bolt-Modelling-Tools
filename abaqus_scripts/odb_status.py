"""
Progress of a running bolt job, read from a copy of its output database.

    abaqus python odb_status.py <odb> <head or nut> <result.json>

Writes the force-deformation curve, the elongation of the thread link and the first frame
with damage in the bolt. Used by hsbolt.abaqus.failure_reached().
"""
import json
import sys
from odbAccess import openOdb

path, load_at, out = sys.argv[1], sys.argv[2], sys.argv[3]
odb = openOdb(path, readOnly=True)
loaded, sign = ('RP_HEAD', 1.0) if load_at == 'head' else ('RP_NUT', -1.0)
point = odb.rootAssembly.nodeSets[loaded]
link = odb.rootAssembly.elementSets['LINK'] if 'LINK' in odb.rootAssembly.elementSets.keys() else None
insts = [i for n, i in odb.rootAssembly.instances.items() if n.startswith('BOLT')]
frames = odb.steps['LOAD'].frames
res = {'deformation': [], 'force': [], 'link_elongation': []}
for fr in frames:
    fo = fr.fieldOutputs
    res['deformation'].append(sign * float(fo['U'].getSubset(region=point).values[0].data[1]))
    res['force'].append(sign * float(fo['RF'].getSubset(region=point).values[0].data[1]))
    try:
        res['link_elongation'].append(float(fo['CU'].getSubset(region=link).values[0].data[0]))
    except Exception:
        res['link_elongation'].append(0.0)


def sdeg_max(i):
    m = 0.0
    for inst in insts:
        vals = frames[i].fieldOutputs['SDEG'].getSubset(region=inst).values
        if vals:
            m = max(m, max(v.data for v in vals))
    return m


res['init_frame'] = None
if len(frames) and sdeg_max(len(frames) - 1) > 0.0:
    lo, hi = 0, len(frames) - 1          # damage never decreases, so bisection works
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if sdeg_max(mid) > 0.0:
            hi = mid
        else:
            lo = mid
    res['init_frame'] = hi
odb.close()
with open(out, 'w') as f:
    json.dump(res, f)
