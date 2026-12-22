#!/usr/bin/env python3
"""Offline historical keyframe/landmark BA over independent KLT tracks.

This does not touch live SLAM state. Pose variables are small world-left
corrections to recorded image-time TUM poses. Reprojection, weak LIO/depth
priors and correction smoothness are separate residual groups.
"""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.sparse import lil_matrix
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares

from track_history import PoseLookup, RCL, PCL


def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def project(R_wb, t_wb, p_w, K):
    p_b = R_wb.T @ (p_w-t_wb)
    p_c = RCL @ p_b + PCL
    z = p_c[2]
    if z <= 0.2:
        return None, None
    uv = np.array([K[0, 0]*p_c[0]/z+K[0, 2],
                   K[1, 1]*p_c[1]/z+K[1, 2]])
    # Use the exact supplied Rcl/Pcl contract p_c=Rcl p_b+Pcl. The calibrated
    # matrix has ~1e-6 nonorthogonality, so do not substitute a transpose-only
    # inverse or assert an exact rigid inverse identity here.
    dpi = np.array([[K[0, 0]/z, 0, -K[0, 0]*p_c[0]/z**2],
                    [0, K[1, 1]/z, -K[1, 1]*p_c[1]/z**2]])
    dpc_db = RCL
    # R' = Exp(dth) R_wb, hence R'^T(p_w-t) =
    # R_wb^T Exp(-dth)(p_w-t). Equivalent derivative forms are
    # R_wb^T skew(p_w-t_wb) and skew(p_b) R_wb^T, where p_b=R_wb^T(p_w-t).
    p_b = R_wb.T @ (p_w-t_wb)
    dpb_dr = skew(p_b) @ R_wb.T
    dpb_dt = -R_wb.T
    # World-left perturbation: R'=Exp(dth)R, t'=t+dp.
    dR = dpc_db @ dpb_dr
    dt = dpc_db @ dpb_dt
    J = np.zeros((2, 9))
    J[:, 0:3] = dpi @ dR
    J[:, 3:6] = dpi @ dt
    dpc_dw = RCL @ R_wb.T
    J[:, 6:9] = dpi @ dpc_dw
    return uv, J


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tracks', required=True)
    ap.add_argument('--poses', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--keyframe-stride', type=int, default=3)
    ap.add_argument('--min-observations', type=int, default=4)
    ap.add_argument('--max-tracks', type=int, default=1800)
    ap.add_argument('--track-prefilter-px', type=float, default=5.0)
    ap.add_argument('--track-prefilter-p90-px', type=float, default=8.0)
    ap.add_argument('--pixel-sigma', type=float, default=1.0)
    ap.add_argument('--prior-translation-sigma', type=float, default=0.20)
    ap.add_argument('--prior-rotation-sigma-deg', type=float, default=2.0)
    ap.add_argument('--landmark-prior-sigma', type=float, default=0.10)
    ap.add_argument('--fix-landmarks', action='store_true')
    ap.add_argument('--smooth-translation-sigma', type=float, default=0.03)
    ap.add_argument('--smooth-rotation-sigma-deg', type=float, default=0.30)
    ap.add_argument('--loss-scale-px', type=float, default=3.0)
    ap.add_argument('--holdout-mode', choices=['frame', 'track'], default='frame')
    ap.add_argument('--max-nfev', type=int, default=35)
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=False)
    data = json.loads(Path(args.tracks).read_text())
    K = np.asarray(data['camera_K'])
    pose = PoseLookup(args.poses)
    image_scan = {r['image']: r['scan'] for r in data['images']}

    # Pre-filter whole tracks, not individual observations: a landmark with
    # inconsistent historical KLT measurements must not drag a keyframe pose.
    pose0 = PoseLookup(args.poses)
    image0 = {r['image']: r for r in data['images']}
    filtered = []
    prefilter_rejected = 0
    for tr in data['tracks']:
        if len(tr['obs']) < args.min_observations or not np.isfinite(tr['p_w']).all():
            continue
        errs = []
        for im, u, v in tr['obs']:
            R, t = pose0.at(image0[im]['stamp'])
            uv, _ = project(R, t, np.asarray(tr['p_w']), K)
            if uv is not None:
                errs.append(np.linalg.norm(uv-[u, v]))
        if len(errs) < 2 or np.median(errs) > args.track_prefilter_px or \
                np.percentile(errs, 90) > args.track_prefilter_p90_px:
            prefilter_rejected += 1
            continue
        filtered.append(tr)
    tracks = filtered
    tracks.sort(key=lambda t: (-len(t['obs']), t['id']))
    tracks = tracks[:args.max_tracks]
    image_ids = sorted({int(o[0]) for t in tracks for o in t['obs']})
    kf_ids = set(image_ids[::args.keyframe_stride])
    # Ensure each track has at least one optimized observation when possible.
    observations = []
    for ti, tr in enumerate(tracks):
        obs = [o for o in tr['obs'] if int(o[0]) in kf_ids]
        if len(obs) < 2:
            continue
        for oi, o in enumerate(obs):
            if args.holdout_mode == 'frame':
                # Every fifth image is an entire-frame holdout.
                holdout = (int(o[0]) % 5 == 0)
            else:
                # Every fifth track is an entire-landmark holdout. Its images
                # remain constrained by the other 80% of tracks.
                holdout = (ti % 5 == 0)
            observations.append((ti, int(o[0]), float(o[1]), float(o[2]),
                                  holdout))
    used_track_ids = sorted({o[0] for o in observations})
    remap_t = {old: i for i, old in enumerate(used_track_ids)}
    kf_ids = sorted({o[1] for o in observations})
    remap_k = {old: i for i, old in enumerate(kf_ids)}
    nt, nk = len(used_track_ids), len(kf_ids)
    base = []
    scan_rows = {int(s['scan']): s for s in csv.DictReader(
        (Path(args.poses).parent/'body_scans.csv').open())}
    for im in kf_ids:
        image_row = next(r for r in data['images'] if r['image'] == im)
        stamp = image_row['stamp']
        R, t = pose.at(stamp)
        scan = scan_rows[int(image_row['scan'])]
        vals = [float(x) for x in scan['old_host_R_colmajor'].split(';')]
        R_scan0 = np.asarray(vals).reshape(3, 3, order='F')
        t_scan0 = np.asarray([float(x) for x in scan['old_host_p'].split(';')])
        base.append((R, t, stamp, R_scan0, t_scan0))
    landmark0 = np.asarray([tracks[ti]['p_w'] for ti in used_track_ids])
    n_lm_vars = 0 if args.fix_landmarks else 3*nt
    x0 = np.zeros(6*nk+n_lm_vars)
    if not args.fix_landmarks:
        x0[6*nk:] = landmark0.reshape(-1)

    def unpack(x):
        delta = x[:6*nk].reshape(nk, 6)
        landmarks = landmark0 if args.fix_landmarks else x[6*nk:].reshape(nt, 3)
        return delta, landmarks

    def evaluate(x, need_jac=False):
        delta, landmarks = unpack(x)
        residuals = []
        rows, cols, vals = [], [], []
        row = 0
        stats = {'train_residuals': 0, 'holdout_residuals': 0,
                 'invalid_train': 0, 'invalid_holdout': 0}

        def add_res(value, jac_entries=None):
            nonlocal row
            residuals.extend(np.atleast_1d(value).tolist())
            if need_jac and jac_entries:
                for col, block in jac_entries:
                    for rr in range(block.shape[0]):
                        for cc in range(block.shape[1]):
                            if block[rr, cc] != 0:
                                rows.append(row+rr); cols.append(col+cc)
                                vals.append(block[rr, cc])
            row += len(np.atleast_1d(value))

        for ti, im, u, v, holdout in observations:
            ki = remap_k[im]
            d = delta[ki]
            R0, t0, _, _, _ = base[ki]
            R = Rotation.from_rotvec(d[:3]).as_matrix() @ R0
            t = t0+d[3:6]
            p_w = landmarks[remap_t[ti]]
            uv, J = project(R, t, p_w, K)
            if holdout:
                if uv is not None:
                    stats['holdout_residuals'] += 1
                else:
                    stats['invalid_holdout'] += 1
                continue
            stats['train_residuals'] += 1
            if uv is None:
                stats['invalid_train'] += 1
                # Fixed dimension during line search. Robust loss rejects the
                # impossible geometry without aborting the whole optimization.
                add_res(np.array([1e3, 1e3]))
                continue
            r = (uv-np.array([u, v]))/args.pixel_sigma
            entries = [(6*ki, J[:, 0:6]/args.pixel_sigma)]
            if not args.fix_landmarks:
                entries.append((6*nk+3*remap_t[ti], J[:, 6:9]/args.pixel_sigma))
            add_res(r, entries)

        if not args.fix_landmarks:
            for j, ti in enumerate(used_track_ids):
                p0 = np.asarray(tracks[ti]['p_w'])
                add_res((landmarks[j]-p0)/args.landmark_prior_sigma,
                        [(6*nk+3*j, np.eye(3)/args.landmark_prior_sigma)])

        for ki in range(nk):
            rs = args.prior_rotation_sigma_deg*np.pi/180
            add_res(delta[ki, :3]/rs, [(6*ki, np.eye(3)/rs)])
            add_res(delta[ki, 3:6]/args.prior_translation_sigma,
                    [(6*ki+3, np.eye(3)/args.prior_translation_sigma)])
            if ki:
                dr = delta[ki, :3]-delta[ki-1, :3]
                dp = delta[ki, 3:6]-delta[ki-1, 3:6]
                add_res(dr/(args.smooth_rotation_sigma_deg*np.pi/180),
                        [(6*(ki-1), -np.eye(3)/(args.smooth_rotation_sigma_deg*np.pi/180)),
                         (6*ki, np.eye(3)/(args.smooth_rotation_sigma_deg*np.pi/180))])
                add_res(dp/args.smooth_translation_sigma,
                        [(6*(ki-1)+3, -np.eye(3)/args.smooth_translation_sigma),
                         (6*ki+3, np.eye(3)/args.smooth_translation_sigma)])
        if need_jac:
            Jsp = lil_matrix((row, len(x)))
            Jsp[rows, cols] = vals
            return np.asarray(residuals), Jsp.tocsr(), stats
        return np.asarray(residuals), stats

    def holdout_errors(x):
        delta, landmarks = unpack(x)
        errors = []
        for ti, im, u, v, holdout in observations:
            if not holdout:
                continue
            ki = remap_k[im]
            R0, t0, _, _, _ = base[ki]
            d = delta[ki]
            R = Rotation.from_rotvec(d[:3]).as_matrix() @ R0
            t = t0+d[3:6]
            uv, _ = project(R, t, landmarks[remap_t[ti]], K)
            if uv is not None:
                errors.append(float(np.linalg.norm(uv-[u, v])))
        return np.asarray(errors)

    r0, stats0 = evaluate(x0)
    hold0 = holdout_errors(x0)
    print('initial residuals', len(r0), 'tracks', nt, 'keyframes', nk,
          'holdout', len(hold0), flush=True)
    result = least_squares(
        lambda x: evaluate(x, False)[0], x0,
        jac=lambda x: evaluate(x, True)[1], method='trf',
        loss='huber', f_scale=args.loss_scale_px, max_nfev=args.max_nfev,
        verbose=2, x_scale='jac', ftol=1e-7, xtol=1e-7, gtol=1e-7)
    delta, landmarks = unpack(result.x)
    r1, stats1 = evaluate(result.x)

    # Independent holdout evaluation using final poses/landmarks.
    hold = holdout_errors(result.x)

    pose_rows = []
    for ki, im in enumerate(kf_ids):
        R0, t0, stamp, _, _ = base[ki]
        d = delta[ki]
        pose_rows.append({'image': im, 'stamp': stamp,
                          'scan': image_scan.get(im),
                          'rotation_delta_deg': float(np.linalg.norm(d[:3])*180/np.pi),
                          'translation_delta_m': float(np.linalg.norm(d[3:6])),
                          'drot_vec': d[:3].tolist(), 'dp_world': d[3:6].tolist(),
                          'R0': R0.tolist(), 't0': t0.tolist(),
                          'R1': (Rotation.from_rotvec(d[:3]).as_matrix() @ R0).tolist(),
                          't1': (t0+d[3:6]).tolist()})
    summary = {
        'schema': 'history_keyframe_ba_v1', 'tracks': nt, 'keyframes': nk,
        'holdout_mode': args.holdout_mode,
        'observations': len(observations), 'optimizer_success': bool(result.success),
        'optimizer_message': result.message, 'nfev': result.nfev,
        'initial_cost': float(0.5*np.sum(
            np.where(np.abs(r0) <= args.loss_scale_px, r0*r0,
                     2*args.loss_scale_px*np.abs(r0)-args.loss_scale_px**2))),
        'final_cost': float(result.cost),
        'initial_linear_cost': float(0.5*np.sum(r0*r0)),
        'final_linear_cost': float(0.5*np.sum(r1*r1)),
        'initial_residual_stats': stats0, 'final_residual_stats': stats1,
        'holdout_count': len(hold),
        'holdout_before_px_percentiles': np.percentile(hold0, [50, 75, 90, 95, 99]).tolist()
            if len(hold0) else [],
        'holdout_after_px_percentiles': np.percentile(hold, [50, 75, 90, 95, 99]).tolist()
            if len(hold) else [],
        'holdout_median_ratio_after_before': float(np.median(hold)/np.median(hold0))
            if len(hold) and len(hold0) else None,
        'rotation_delta_deg_percentiles': np.percentile(
            [p['rotation_delta_deg'] for p in pose_rows], [50, 90, 100]).tolist(),
        'translation_delta_m_percentiles': np.percentile(
            [p['translation_delta_m'] for p in pose_rows], [50, 90, 100]).tolist(),
        'scope': 'Offline diagnostic BA, not an online estimator or absolute accuracy proof.'}
    (out/'optimized_poses.json').write_text(json.dumps(
        {'summary': summary, 'poses': pose_rows}, indent=2)+'\n')
    (out/'landmarks.json').write_text(json.dumps(
        [{'track': old, 'p_w': landmarks[remap_t[old]].tolist(),
          'fixed': bool(args.fix_landmarks)}
         for old in used_track_ids], indent=2)+'\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
