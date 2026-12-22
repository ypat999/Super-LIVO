#!/usr/bin/env python3
"""Apply BA image-time world-left corrections to the associated scan-end poses.

The correction is treated as locally constant over the small image/scan offset.
Each scan is rigidly transformed; no point filtering, voxelization or dedup.
"""
import argparse,csv,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from apply_pose_corrections import read_pcd,write_pcd

ROOT=Path('/home/ywj/slam_data/output/b_lite_20261214/full_validation_20261215')
ap=argparse.ArgumentParser()
ap.add_argument('--run',required=True)
ap.add_argument('--corrections',required=True)
ap.add_argument('--out',required=True)
ap.add_argument('--start-scan',type=int,default=500)
ap.add_argument('--end-scan',type=int,default=1050)
ap.add_argument('--rotation-only',action='store_true')
args=ap.parse_args()
run=Path(args.run);out=Path(args.out);out.mkdir(parents=True,exist_ok=False)
doc=json.loads(Path(args.corrections).read_text())
cp=sorted(doc['poses'],key=lambda p:p['stamp'])
ct=np.array([p['stamp'] for p in cp])
cs=Slerp(ct,Rotation.from_rotvec(np.array([p['drot_vec'] for p in cp])))
cdp=np.array([p['dp_world'] for p in cp])
frames=list(csv.DictReader((run/'runtime_frames.csv').open()))
fstamps=np.array([float(r['stamp']) for r in frames])
scans=list(csv.DictReader((run/'body_scans.csv').open()))
_,orig=read_pcd(run/'lio_dense_world.pcd')
offs=np.cumsum([0]+[int(s['n_points']) for s in scans])
chunks=[];rgba=[];meta=[]
for i in range(args.start_scan,min(args.end_scan,len(scans))):
    s=scans[i];stamp=float(s['stamp'])
    j=int(np.argmin(np.abs(fstamps-stamp)))
    assert abs(fstamps[j]-stamp)<2e-3,(i,fstamps[j]-stamp)
    source=float(frames[j]['source_stamp'])
    if source<=0:
        iid=frames[j]['image_id']
        source=next(float(x['source_stamp']) for x in frames
                    if x['image_id']==iid and float(x['source_stamp'])>0)
    st=float(np.clip(source,ct[0],ct[-1]))
    k=int(np.clip(np.searchsorted(ct,st),1,len(ct)-1))
    w=(st-ct[k-1])/(ct[k]-ct[k-1])
    dR=cs([st])[0].as_matrix()
    dp=np.zeros(3) if args.rotation_only else (1-w)*cdp[k-1]+w*cdp[k]
    vals=[float(x) for x in s['old_host_R_colmajor'].split(';')]
    R0=np.array(vals).reshape(3,3,order='F')
    t0=np.array([float(x) for x in s['old_host_p'].split(';')])
    a,b=offs[i],offs[i+1]
    xyz=np.stack([orig['x'][a:b],orig['y'][a:b],orig['z'][a:b]],1).astype(float)
    xyz_new=(xyz-t0)@dR.T+t0+dp
    chunks.append(xyz_new.astype(np.float32));rgba.append(orig['rgba'][a:b].copy())
    meta.append({'scan':int(i),'stamp':stamp,'source_stamp':source,'points':int(b-a),
                 'drot_vec':Rotation.from_matrix(dR).as_rotvec().tolist(),
                 'dp_world':dp.tolist(),'R0':R0.tolist(),'t0':t0.tolist(),
                 'R1':(dR@R0).tolist(),'t1':(t0+dp).tolist()})
xyz=np.concatenate(chunks);colors=np.concatenate(rgba)
data=np.empty(len(xyz),dtype=orig.dtype)
for name in orig.dtype.names:data[name]=0
data['x'],data['y'],data['z']=xyz.T;data['rgba']=colors
with (run/'lio_dense_world.pcd').open('rb') as f:
    lines=[]
    while True:
        line=f.readline();lines.append(line)
        if line.startswith(b'DATA'):break
header=b'\n'.join((f'POINTS {len(data)}' if line.startswith(b'POINTS ') else
                   f'WIDTH {len(data)}' if line.startswith(b'WIDTH ') else
                   line.decode().rstrip('\n')).encode() for line in b''.join(lines).splitlines())+b'\n'
write_pcd(out/'corrected_original_color.pcd',header,data)
(out/'scan_corrections.json').write_text(json.dumps(meta,indent=2)+'\n')
print(json.dumps({'scans':len(meta),'points':len(data),'rotation_only':args.rotation_only,
                  'dp_norm_p50_p90_max':np.percentile(np.linalg.norm(cdp,axis=1),[50,90,100]).tolist()},indent=2))
