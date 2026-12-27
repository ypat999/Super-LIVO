#!/usr/bin/env python3
import csv,json,statistics,sys
from collections import Counter,defaultdict
from pathlib import Path
import numpy as np
run=Path(sys.argv[1])
p=run/'nonlinear_perturbation.csv'
rows=list(csv.DictReader(p.open()))
for r in rows:
    for k in ('rotation_recovery_fraction','position_recovery_fraction','rotation_error_rad','position_error_m','final_rms_px','baseline_rms_px'):
        if r[k] not in ('','None'):r[k]=float(r[k])
        else:r[k]=None
    r['converged']=r['converged']=='True'

def quant(x,q):
    return float(np.quantile(np.asarray(x,float),q)) if x else None
summary={}
for mode in sorted(set(r['prior'] for r in rows)):
    mm=[r for r in rows if r['prior']==mode]
    summary[mode]={'rows':len(mm),'converged':sum(r['converged'] for r in mm),
                   'failure_reasons':dict(Counter(r['failure_reason'] for r in mm if not r['converged'])),
                   'by_axis':{}}
    for axis in sorted(set(r['axis'] for r in mm)):
        aa=[r for r in mm if r['axis']==axis]
        rr=[r for r in aa if r['converged']]
        key='rotation_recovery_fraction' if axis.startswith('r') else 'position_recovery_fraction'
        vals=[r[key] for r in rr if r[key] is not None]
        summary[mode]['by_axis'][axis]={
            'rows':len(aa),'converged':len(rr),
            'recovery_p10_converged':quant(vals,.1),'recovery_p50_converged':quant(vals,.5),
            'recovery_p90_converged':quant(vals,.9),
            'recovery_median_all_with_failures_as_unrecovered':quant([
                r[key] if r['converged'] and r[key] is not None else 0.0 for r in aa],.5)}
        for mag in sorted(set(r['magnitude'] for r in aa),key=float):
            am=[r for r in aa if r['magnitude']==mag]
            print(mode,axis,mag,'n',len(am),'conv',sum(r['converged'] for r in am),
                  'rec50',np.median([r[key] for r in am if r['converged'] and r[key] is not None]) if any(r['converged'] for r in am) else None,
                  'reasons',Counter(r['failure_reason'] for r in am if not r['converged']))
(run/'recovery_summary.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary,indent=2))
