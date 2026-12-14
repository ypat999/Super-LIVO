#!/usr/bin/env python3
"""Fixed-observation nonlinear pose recovery for B geometry factors.

The input CSV is the opt-in host observation dump. Rotation uses right-body
perturbation and translation is world-additive, matching factor_math.hpp.
No feature retracking, map update or outlier re-association is performed.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from collections import defaultdict
from pathlib import Path

import numpy as np


def quat_matrix(q):
    x, y, z, w = q
    n = x*x + y*y + z*z + w*w
    s = 2.0 / max(n, 1e-30)
    return np.array([
        [1-s*(y*y+z*z), s*(x*y-z*w), s*(x*z+y*w)],
        [s*(x*y+z*w), 1-s*(x*x+z*z), s*(y*z-x*w)],
        [s*(x*z-y*w), s*(y*z+x*w), 1-s*(x*x+y*y)]])


def pose_from_row(row, prefix=''):
    # Matrix columns are stored in column-major order in the diagnostic CSV.
    values = np.fromstring(row[prefix + 'T_wi_image_colmajor'], sep=';')
    if values.size != 16:
        raise ValueError('T_wi_image_colmajor must have 16 values')
    return values.reshape(4, 4, order='F')


def matrix_from_csv(text):
    return np.fromstring(text, sep=';').reshape(4, 4, order='F')


def skew(v):
    x, y, z = v
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], float)


def exp_rot(w):
    theta = np.linalg.norm(w)
    K = skew(w)
    if theta < 1e-10:
        return np.eye(3) + K + 0.5 * K @ K
    return (np.eye(3) + np.sin(theta)/theta * K +
            (1-np.cos(theta))/(theta*theta) * K @ K)


def perturb(T, dr, dp):
    out = T.copy()
    out[:3, :3] = out[:3, :3] @ exp_rot(dr)
    out[:3, 3] += dp
    return out


def project(T_wb, T_bc, p_w, K):
    R_wb, t_wb = T_wb[:3, :3], T_wb[:3, 3]
    R_bc, t_bc = T_bc[:3, :3], T_bc[:3, 3]
    q_i = R_wb.T @ (p_w - t_wb)
    p_c = R_bc.T @ (q_i - t_bc)
    if p_c[2] <= 0.05 or not np.isfinite(p_c).all():
        return None, None
    uv = np.array([K[0]*p_c[0]/p_c[2] + K[2],
                   K[1]*p_c[1]/p_c[2] + K[3]])
    return uv, (q_i, p_c)


def jacobian(T_wb, T_bc, p_w, K):
    R_wb, t_wb = T_wb[:3, :3], T_wb[:3, 3]
    R_bc, t_bc = T_bc[:3, :3], T_bc[:3, 3]
    q_i = R_wb.T @ (p_w - t_wb)
    p_c = R_bc.T @ (q_i - t_bc)
    z = p_c[2]
    if z <= 0.05:
        return None
    fx, fy = K[:2]
    Jpi = np.array([[fx/z, 0, -fx*p_c[0]/(z*z)],
                    [0, fy/z, -fy*p_c[1]/(z*z)]])
    J = np.zeros((2, 6))
    J[:, :3] = Jpi @ R_bc.T @ skew(q_i)
    J[:, 3:] = -Jpi @ R_bc.T @ R_wb.T
    return J


def load_factors(path, host_csv=None):
    host_rows = {}
    if host_csv:
        with Path(host_csv).open(newline='') as f:
            for row in csv.DictReader(f):
                if row.get('diag_schema') == '1':
                    host_rows[(row['host_stamp'], row['sequence'])] = row
    groups = defaultdict(list)
    with Path(path).open(newline='') as f:
        for row in csv.DictReader(f):
            groups[(row['host_stamp'], row['sequence'])].append(row)
    factors = []
    for key, rows in groups.items():
        r = rows[0]
        T_i = matrix_from_csv(r['T_wi_image_colmajor'])
        T_bc = matrix_from_csv(r['T_bc_colmajor'])
        K = np.array([float(r['fx']), float(r['fy']),
                      float(r['cx']), float(r['cy'])])
        quality = float(r['quality'])
        obs = []
        for row in rows:
            obs.append({
                'p_w': np.array([float(row['point_w_x']), float(row['point_w_y']),
                                 float(row['point_w_z'])]),
                'uv': np.array([float(row['u']), float(row['v'])]),
                'variance': max(0.25, float(row['variance'])),
                'obs_weight': float(row['obs_weight']),
                'valid': int(row['valid']) != 0,
            })
        host = host_rows.get(key)
        P = None
        if host is not None and host.get('P6_solve_colmajor'):
            P = np.fromstring(host['P6_solve_colmajor'], sep=';').reshape(6, 6, order='F')
        factors.append({'key': key, 'T': T_i, 'T_bc': T_bc, 'K': K,
                        'quality': quality, 'obs': obs,
                        'T_rel': matrix_from_csv(r['T_image_from_host_colmajor']),
                        'P_host': P})
    return factors


def accumulate(factor, T, gate_delta=3.0):
    H = np.zeros((6, 6)); b = np.zeros(6); sse = 0.0
    used = 0; rejected = 0
    for o in factor['obs']:
        if not o['valid']:
            rejected += 1; continue
        uv, _ = project(T, factor['T_bc'], o['p_w'], factor['K'])
        if uv is None:
            rejected += 1; continue
        residual = o['uv'] - uv
        norm = np.linalg.norm(residual)
        if norm > 60.0 or not np.isfinite(norm):
            rejected += 1; continue
        J = jacobian(T, factor['T_bc'], o['p_w'], factor['K'])
        if J is None:
            rejected += 1; continue
        huber = min(1.0, gate_delta/max(gate_delta, norm))
        weight = factor['quality'] * o['obs_weight'] * huber / o['variance']
        H += weight * J.T @ J
        b += weight * J.T @ residual
        sse += float(residual @ residual)
        used += 1
    return H, b, sse, used, rejected


def recovery_metrics(T_est, T_truth):
    R_err = T_truth[:3, :3].T @ T_est[:3, :3]
    theta = math.acos(float(np.clip((np.trace(R_err)-1)/2, -1, 1)))
    dp_err = np.linalg.norm(T_est[:3, 3] - T_truth[:3, 3])
    return theta, dp_err


def pose_error(T, T_reference):
    R_err = T_reference[:3, :3].T @ T[:3, :3]
    theta = math.acos(float(np.clip((np.trace(R_err)-1)/2, -1, 1)))
    if theta < 1e-10:
        dr = np.zeros(3)
    else:
        v = np.array([R_err[2, 1]-R_err[1, 2],
                      R_err[0, 2]-R_err[2, 0],
                      R_err[1, 0]-R_err[0, 1]]) * (theta/(2*math.sin(theta)))
        dr = v
    return np.r_[dr, T[:3, 3]-T_reference[:3, 3]]


def host_image_map(Th, Ti):
    Ra = Th[:3, :3].T @ Ti[:3, :3]
    M = np.eye(6)
    M[:3, :3] = Ra.T
    M[3:, :3] = -skew(Ti[:3, 3] - Th[:3, 3]) @ Th[:3, :3]
    return M


def solve(factor, T0, prior_P=None, T_prior=None, T_rel=None, max_iterations=20):
    T = T0.copy()
    T_prior = T0.copy() if T_prior is None else T_prior.copy()
    P_inv = np.linalg.inv(prior_P) if prior_P is not None else None
    history = []
    for it in range(max_iterations):
        Ti = T @ T_rel if T_rel is not None else T
        H, b, sse, used, rejected = accumulate(factor, Ti)
        if T_rel is not None:
            M = host_image_map(T, Ti)
            H = M.T @ H @ M
            b = M.T @ b
        if used < 8 or not np.isfinite(H).all() or not np.isfinite(b).all():
            return {'converged': False, 'iterations': it, 'used': used,
                    'reason': 'insufficient_or_nonfinite', 'T': T,
                    'rms': math.sqrt(sse/max(1, used))}
        information = b.copy()
        if P_inv is not None:
            # Iterated ESKF prior term: (P^-1+H)dx=b-P^-1 e_prior,
            # where e_prior is the accumulated correction from the prior mean.
            e_prior = pose_error(T, T_prior)
            information -= P_inv @ e_prior
        A = H if P_inv is None else H + P_inv
        try:
            dx = np.linalg.solve(A, information)
        except np.linalg.LinAlgError:
            return {'converged': False, 'iterations': it, 'used': used,
                    'reason': 'singular_normal_equation', 'T': T,
                    'rms': math.sqrt(sse/max(1, used))}
        if not np.isfinite(dx).all() or np.linalg.norm(dx[:3]) > 1.0 or \
                np.linalg.norm(dx[3:]) > 5.0:
            return {'converged': False, 'iterations': it, 'used': used,
                    'reason': 'nonfinite_or_excessive_step', 'T': T,
                    'rms': math.sqrt(sse/max(1, used))}
        T = perturb(T, dx[:3], dx[3:])
        history.append(float(np.linalg.norm(dx)))
        if np.linalg.norm(dx[:3]) < 1e-9 and np.linalg.norm(dx[3:]) < 1e-8:
            return {'converged': True, 'iterations': it+1, 'used': used,
                    'reason': '', 'T': T, 'step_norms': history}
    Ti = T @ T_rel if T_rel is not None else T
    H, b, sse, used, rejected = accumulate(factor, Ti)
    return {'converged': False, 'iterations': max_iterations, 'used': used,
            'reason': 'iteration_limit', 'T': T, 'step_norms': history,
            'rms': math.sqrt(sse/max(1, used))}


def synthetic_factor():
    T = np.eye(4)
    T[:3, :3] = exp_rot(np.array([0.1, -0.05, 0.08]))
    T[:3, 3] = np.array([0.4, -0.2, 0.1])
    T_bc = np.eye(4)
    T_bc[:3, 3] = np.array([0.02, 0.05, -0.01])
    K = np.array([1000., 1000., 640., 512.])
    rng = np.random.default_rng(7)
    obs = []
    # Distributed depths/directions; not a degeneracy assertion.
    for x in np.linspace(-2.5, 2.5, 12):
        for y in np.linspace(-1.5, 1.5, 8):
            p_c = np.array([x, y, rng.uniform(3.0, 8.0)])
            p_i = T_bc[:3, :3] @ p_c + T_bc[:3, 3]
            p_w = T[:3, :3] @ p_i + T[:3, 3]
            uv, _ = project(T, T_bc, p_w, K)
            obs.append({'p_w': p_w, 'uv': uv, 'variance': 100.0,
                        'obs_weight': 1.0, 'valid': True})
    return {'key': ('synthetic', '0'), 'T': T, 'T_bc': T_bc,
            'K': K, 'quality': 1.0, 'obs': obs}


def self_test():
    f = synthetic_factor()
    H, b, *_ = accumulate(f, f['T'])
    assert np.linalg.norm(b) < 1e-6, np.linalg.norm(b)
    # Numerical Jacobian check on one observation.
    o = f['obs'][20]
    J = jacobian(f['T'], f['T_bc'], o['p_w'], f['K'])
    eps = 1e-6
    max_err = 0.0
    for k in range(6):
        dr = np.zeros(3); dp = np.zeros(3)
        if k < 3: dr[k] = eps
        else: dp[k-3] = eps
        Up, _ = project(perturb(f['T'], dr, dp), f['T_bc'], o['p_w'], f['K'])
        Um, _ = project(perturb(f['T'], -dr, -dp), f['T_bc'], o['p_w'], f['K'])
        fd = (Up-Um)/(2*eps)
        max_err = max(max_err, float(np.max(np.abs(fd-J[:, k]))))
    assert max_err < 1e-4, max_err
    for dr, dp in [(np.array([0.01, 0, 0]), np.zeros(3)),
                   (np.zeros(3), np.array([0.03, 0, 0]))]:
        T0 = perturb(f['T'], dr, dp)
        result = solve(f, T0)
        assert result['converged'], result['reason']
        rot_err, pos_err = recovery_metrics(result['T'], f['T'])
        assert rot_err < 1e-7 and pos_err < 1e-6, (rot_err, pos_err)
    print(json.dumps({'self_test': 'PASS', 'jacobian_max_abs_error': max_err,
                      'identity_b_norm': float(np.linalg.norm(b))}))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--observations', type=Path)
    ap.add_argument('--host-debug', type=Path,
                    help='factor_information_debug.csv for recorded P and relative pose')
    ap.add_argument('--out', type=Path)
    ap.add_argument('--self-test', action='store_true')
    ap.add_argument('--max-factors', type=int, default=3)
    args = ap.parse_args()
    if args.self_test:
        self_test()
        if not args.observations:
            return
    if not args.observations or not args.out:
        ap.error('--observations and --out are required unless only --self-test')
    factors = load_factors(args.observations, args.host_debug)[:args.max_factors]
    args.out.mkdir(parents=True, exist_ok=True)
    rows = []
    for fi, f in enumerate(factors):
        T_host = f['T'] @ np.linalg.inv(f['T_rel']) if f.get('T_rel') is not None else f['T']
        Ti0 = f['T']
        H0, b0, sse0, used0, rejected0 = accumulate(f, Ti0)
        base_rms = math.sqrt(sse0/max(1, used0))
        for axis in ('rx', 'ry', 'rz', 'tx', 'ty', 'tz'):
            magnitudes = ([0.1, 0.3, 0.5, 1.0] if axis.startswith('r')
                          else [0.01, 0.03, 0.05, 0.10])
            for mag in magnitudes:
                dr = np.zeros(3); dp = np.zeros(3)
                idx = 'xyz'.index(axis[1])
                (dr if axis[0] == 'r' else dp)[idx] = math.radians(mag) if axis[0] == 'r' else mag
                T0 = perturb(T_host, dr, dp) if f.get('T_rel') is not None else perturb(f['T'], dr, dp)
                modes = ['visual_only']
                if f.get('P_host') is not None:
                    modes.append('host_P_sensitivity')
                for prior in modes:
                    P = f.get('P_host') if prior == 'host_P_sensitivity' else None
                    result = solve(f, T0, prior_P=P, T_prior=T0,
                                   T_rel=f.get('T_rel'))
                    rot_err, pos_err = recovery_metrics(result['T'], T_host)
                    rec_rot = 1.0 - rot_err/max(1e-30, np.linalg.norm(dr))
                    rec_pos = 1.0 - pos_err/max(1e-30, np.linalg.norm(dp))
                    rows.append({'factor_index': fi, 'factor_key': f['key'],
                                 'axis': axis, 'magnitude': mag, 'prior': prior,
                                 'perturbation_frame': 'host_imu' if f.get('T_rel') is not None else 'image_body',
                                 'baseline_used': used0, 'baseline_rms_px': base_rms,
                                 'converged': result['converged'],
                                 'iterations': result['iterations'],
                                 'failure_reason': result['reason'],
                                 'rotation_error_rad': rot_err,
                                 'position_error_m': pos_err,
                                 'rotation_recovery_fraction': rec_rot,
                                 'position_recovery_fraction': rec_pos,
                                 'final_rms_px': result.get('rms')})
    path = args.out / 'nonlinear_perturbation.csv'
    with path.open('w', newline='') as out:
        writer = csv.DictWriter(out, fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)
    summary = {'factors': len(factors), 'rows': len(rows),
               'converged': sum(r['converged'] for r in rows),
               'prior_note': 'host_P_sensitivity uses the recorded current-host '
                             'LIO P and prior center; it is NOT a historical '
                             'image-time covariance/update+replay. Visual-only '
                             'removes the prior entirely. Fixed observations and '
                             'weights; no retracking, map update or reassociation.'}
    (args.out / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
