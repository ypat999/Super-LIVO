#!/usr/bin/env python3
import argparse, csv, json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
import perturbation_recovery as pr

ap=argparse.ArgumentParser()
ap.add_argument('--observations',required=True,type=Path)
ap.add_argument('--host-debug',required=True,type=Path)
ap.add_argument('--out',required=True,type=Path)
a=ap.parse_args()
factors=pr.load_factors(a.observations,a.host_debug)
host={}
with a.host_debug.open(newline='') as f:
    for r in csv.DictReader(f):
        host[(r['host_stamp'],r['sequence'])]=r
rows=[]
for f in factors:
    r=host.get(f['key'])
    if not r: continue
    H,b,sse,used,rejected=pr.accumulate(f,f['T'])
    # Online H/b are mapped from image-body perturbation to current-host
    # perturbation: H_h=M^T H_i M, b_h=M^T b_i.
    Trel=f['T_rel']
    Th=f['T'] @ np.linalg.inv(Trel)
    Rh=Th[:3,:3]; Ra=Trel[:3,:3]
    M=np.eye(6)
    M[:3,:3]=Ra.T
    M[3:,:3]=-pr.skew(f['T'][:3,3]-Th[:3,3]) @ Rh
    H=M.T@H@M; b=M.T@b
    Honline=np.fromstring(r['H6_colmajor'],sep=';').reshape(6,6,order='F')
    bonline=np.fromstring(r['b6'],sep=';')
    rms=float(np.sqrt(sse/max(1,used)))
    honline_norm=float(np.linalg.norm(Honline));bonline_norm=float(np.linalg.norm(bonline))
    rows.append({'key':f['key'],'used_recomputed':used,'used_online':int(r['first_used']),
                 'rms_recomputed_px':rms,'r_mean_online_px':float(r['first_r_mean_abs_px']),
                 'H_norm_recomputed':float(np.linalg.norm(H)),'H_norm_online':honline_norm,
                 'b_norm_recomputed':float(np.linalg.norm(b)),'b_norm_online':bonline_norm,
                 'H_rel_fro':float(np.linalg.norm(H-Honline)/max(1e-30,honline_norm)),
                 'b_rel_norm':float(np.linalg.norm(b-bonline)/max(1e-30,bonline_norm))})
summary={'factors':len(rows),'rows':rows,
         'note':'Differences can arise from host_from_image mapping, body conversion, '
                'gate/weight details and selected iterations; inspect before claiming exact parity.'}
a.out.write_text(json.dumps(summary,indent=2))
print(json.dumps(summary,indent=2)[:10000])
