#!/usr/bin/env python3
"""NTU VIRAL 里程计精度评测（严格按官方 evaluation_tutorial 协议实现）。

协议要点（https://ntu-aris.github.io/ntu_viral_dataset/evaluation_tutorial.html）：
  1. 真值是棱镜位置，估计是 IMU 体中心 → 先把体→棱镜外参加到估计上：
         P_est += R_est · T_B_prism
     T_B_prism = (-0.293656, -0.012288, -0.273095)
  2. 重采样：对每个估计样本，用其前后两个真值样本内插；若任一侧间隔 > 0.1 s 则丢弃该样本
     （对应官方 combteeth(t_est, t, 0.1)）。
  3. 对齐：对位置做 SE(3) Umeyama（不估尺度），取最小 RMSE 的那个变换。
  4. 指标：ATE = 对齐后位置误差的 RMSE。本脚本另加分位时间段的 ATE，用来显示漂移累积。
  5. 平移 RPE：在同一批已关联棱镜位置上取固定 10 s/30 s 时间对，使用与 ATE
     相同的 SE(3) 对齐；它是 aligned translational RPE，不是无对齐漂移或姿态 RPE。

用法：
  odom_vs_gt.py --gt gt/rtp_01/ground_truth.csv \
                --bag  <rosbag2目录> --topic /lio/odom \
                [--label 名称] [--out png路径] \
                [--json-out ntu_ate_rpe.json] [--samples-out errors.csv]
  可同时给多组：--bag A --topic /lio/odom --bag B --topic /super_livo_visual_a/odom ...

旋转通道（与 exp_records §36.11 的 0.1 s 区间口径对齐）：
  NTU VIRAL 的真值来自全站仪棱镜，**只有位置没有姿态**（四元数列恒为 (0,0,0,1)），
  所以位置 ATE 无法约束旋转。要量旋转必须另找参照：
    --imu-topic /imu/imu --imu-bag <bag目录>
  用陀螺积分出同一区间的旋转 ΔR_imu，与里程计区间旋转 ΔR_est 比较：
      e = log( (R̂ ΔR_imu R̂ᵀ)ᵀ ΔR_est )
  R̂ 是 IMU↔odom 的常值旋转（Kabsch 拟合掉外参/轴系差异），逐轴去中位消掉陀螺零偏，
  剩下的 |e| 才是区间旋转误差。同时扫描时间偏移 δ（雷达/IMU 时钟对齐误差会伪装成旋转误差）。
  真值若带姿态（std > 1e-4）则额外给 GT 参照的旋转 RPE。
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

# 官方 body->prism 平移（m）
T_B_PRISM = np.array([-0.293656, -0.012288, -0.273095])
MAX_GAP_S = 0.1
DEFAULT_RPE_DTS = (10.0, 30.0)
DEFAULT_RPE_TOL_S = 0.1
MIN_ATE_SAMPLES = 20


def load_gt(path):
    """NTU VIRAL ground_truth.csv：列 = time_ns, seq, header_stamp_ns, x,y,z, qx,qy,qz,qw

    返回 (M,8)：[t, x, y, z, qx, qy, qz, qw]。NTU 的四元数列恒为单位四元数（无姿态），
    保留它是为了让下游能显式检查并跳过 GT 旋转通道。
    """
    rows = []
    with open(path) as f:
        header = f.readline().strip().lstrip('%').split(',')
        for line in f:
            p = line.strip().split(',')
            if len(p) < 6:
                continue
            try:
                t = float(p[0]) * 1e-9
                # NTU 官方 CSV: 0=time, 1=seq, 2=header_stamp, 3:6=xyz, 6:10=xyzw。
                vals = [float(x) for x in p[3:6]]
                q = [float(x) for x in p[6:10]] if len(p) >= 10 else [0.0, 0.0, 0.0, 1.0]
                rows.append([t] + vals + q)
            except ValueError:
                continue
    a = np.array(rows)
    if len(a) == 0:
        sys.exit('真值文件为空或格式不符: %s（表头=%s）' % (path, header[:6]))
    a = a[np.argsort(a[:, 0])]
    qs = a[:, 4:8].std(axis=0).max() if len(a) > 2 else 0.0
    print('真值: %s  n=%d  时长 %.1f s  姿态列%s' %
          (os.path.basename(path), len(a), a[-1, 0] - a[0, 0],
           '有效(std=%.3g)' % qs if qs > 1e-4 else '恒定（无姿态真值，旋转只能走 IMU 参照）'))
    return a



def load_odom(bag_dir, topic, time_source='header'):
    """纯 Python 读 ROS2 bag（不需要 source ROS 环境）。"""
    if bag_dir.endswith('.txt') or bag_dir.endswith('.tum'):
        # 官方 FAST-LIVO2 的 Log/result/<seq>.txt 以及 B-Lite lio.tum：
        # TUM 格式 t x y z qx qy qz qw（时间为数据时间）
        rows = []
        for line in open(bag_dir):
            p = line.split()
            if not p or p[0].startswith('#') or len(p) < 8:
                continue
            rows.append([float(x) for x in p[:8]])
        a = np.array(rows)
        print('  官方轨迹文件 %s  n=%d' % (os.path.basename(bag_dir), len(a)))
        return a[np.argsort(a[:, 0])] if len(a) >= 10 else None
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore

    ts = get_typestore(Stores.ROS2_HUMBLE)
    out = []
    with Reader(bag_dir) as r:
        topics = {c.topic for c in r.connections}
        if topic not in topics:
            print('  话题缺失 %s；该 bag 有: %s' % (topic, sorted(topics)))
            return None
        conns = [c for c in r.connections if c.topic == topic]
        for conn, t_ns, raw in r.messages(connections=conns):
            msg = ts.deserialize_cdr(raw, conn.msgtype)
            if time_source == 'header':
                st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            else:
                st = t_ns * 1e-9
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            out.append([st, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    a = np.array(out)
    if len(a) < 10:
        print('  %s 样本过少(%d)' % (topic, len(a)))
        return None
    return a[np.argsort(a[:, 0])]


def quat_to_rot(q):
    x, y, z, w = q
    n = np.linalg.norm([x, y, z, w])
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (y * y + x * x)]])


def interp_gt_at(gt, t_est, allow_endpoint_extrapolation=True):
    """Resample GT with a <=0.1 s gap on each side.

    Historical evaluation clipped the bracketing indices at both ends, so one
    estimate just outside the GT endpoints could use two adjacent GT samples
    with w<0 or w>1.  That behavior is now explicit.  Strict mode accepts the
    closed GT time range tg[0] <= t_est <= tg[-1], including exact endpoints,
    and rejects only actual out-of-range extrapolation.
    """
    tg, pg = gt[:, 0], gt[:, 1:4]
    idx = np.searchsorted(tg, t_est)
    inside = (t_est >= tg[0]) & (t_est <= tg[-1])
    i_hi = np.clip(idx, 1, len(tg) - 1)
    i_lo = i_hi - 1
    dt_lo = t_est - tg[i_lo]
    dt_hi = tg[i_hi] - t_est
    ok = (dt_lo >= -MAX_GAP_S) & (dt_hi >= -MAX_GAP_S) & \
         (np.abs(dt_lo) <= MAX_GAP_S) & (np.abs(dt_hi) <= MAX_GAP_S)
    if not allow_endpoint_extrapolation:
        ok &= inside
    span = tg[i_hi] - tg[i_lo]
    w = np.where(np.abs(span) > 1e-12, (t_est - tg[i_lo]) / np.where(span == 0, 1, span), 0.0)
    p = pg[i_lo] * (1 - w)[:, None] + pg[i_hi] * w[:, None]
    return p, ok


def umeyama_se3(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    C = (dst - mu_d).T @ (src - mu_s) / len(src)
    U, _, Vt = np.linalg.svd(C)
    d = np.sign(np.linalg.det(U @ Vt))
    R = U @ np.diag([1, 1, d]) @ Vt
    t = mu_d - R @ mu_s
    return R, t


# ===================== 旋转区间 RPE（IMU 参照 / GT 参照） =====================

def load_imu(bag_dir, topic):
    """读 sensor_msgs/Imu 的角速度 → (N,4) [t, gx, gy, gz]（t 取 header.stamp）。"""
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore

    ts = get_typestore(Stores.ROS2_HUMBLE)
    out = []
    with Reader(bag_dir) as r:
        topics = {c.topic for c in r.connections}
        if topic not in topics:
            print('  IMU 话题缺失 %s；该 bag 有: %s' % (topic, sorted(topics)))
            return None
        conns = [c for c in r.connections if c.topic == topic]
        for conn, _, raw in r.messages(connections=conns):
            m = ts.deserialize_cdr(raw, conn.msgtype)
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            w = m.angular_velocity
            out.append([st, w.x, w.y, w.z])
    a = np.array(out)
    if len(a) < 100:
        print('  IMU 样本过少(%d)' % len(a))
        return None
    a = a[np.argsort(a[:, 0])]
    dt = np.diff(a[:, 0])
    print('IMU: %s   n=%d  时长 %.1f s   间隔 P50 %.1f ms  >50ms 空洞 %d' %
          (topic, len(a), a[-1, 0] - a[0, 0], np.median(dt) * 1e3, int((dt > 0.05).sum())))
    return a


def exp_so3(w):
    th = float(np.linalg.norm(w))
    K = np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])
    if th < 1e-10:
        return np.eye(3) + K + 0.5 * K @ K
    return np.eye(3) + (np.sin(th) / th) * K + ((1.0 - np.cos(th)) / th ** 2) * (K @ K)


def log_so3(R):
    U, _, Vt = np.linalg.svd(R)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        R = U @ np.diag([1.0, 1.0, -1.0]) @ Vt
    c = np.clip((np.trace(R) - 1.0) * 0.5, -1.0, 1.0)
    th = float(np.arccos(c))
    if th < 1e-9:
        return np.zeros(3)
    if np.pi - th < 1e-6:                       # 180° 附近 sinθ→0，用对称部分取轴
        A = 0.5 * (R + np.eye(3))
        k = np.sqrt(np.maximum(np.diag(A), 0.0))
        j = int(np.argmax(k))
        if k[j] > 0:
            k = A[:, j] / k[j]
        k = k / max(np.linalg.norm(k), 1e-12)
        return th * k
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return w * (th / (2.0 * np.sin(th)))


def integrate_gyro_with_status(imu, t0, t1, max_gap_s=0.05):
    """Integrate a complete gyro interval and report why it is unavailable.

    A segment longer than max_gap_s invalidates the whole interval. Silently
    skipping it would produce a plausible but incomplete delta rotation.
    """
    if imu is None:
        return None, 'imu_unavailable'
    if t1 <= t0:
        return None, 'nonpositive_interval'
    if t0 < imu[0, 0] - 1e-3 or t1 > imu[-1, 0] + 1e-3:
        return None, 'outside_imu_coverage'
    i0, i1 = np.searchsorted(imu[:, 0], [t0, t1])
    ts = np.concatenate(([t0], imu[i0:i1, 0], [t1]))
    w0 = np.array([np.interp(t0, imu[:, 0], imu[:, k]) for k in (1, 2, 3)])
    w1 = np.array([np.interp(t1, imu[:, 0], imu[:, k]) for k in (1, 2, 3)])
    w = np.vstack((w0, imu[i0:i1, 1:4], w1))
    R = np.eye(3)
    for j in range(len(ts) - 1):
        dt = ts[j + 1] - ts[j]
        if dt < 0:
            return None, 'nonmonotonic_imu_time'
        if dt == 0:
            continue
        if dt > max_gap_s:
            return None, 'imu_gap_over_%.3fs' % max_gap_s
        R = R @ exp_so3(0.5 * (w[j] + w[j + 1]) * dt)
    return R, 'ok'


def integrate_gyro(imu, t0, t1):
    """Backward-compatible wrapper; incomplete/gappy intervals return None."""
    return integrate_gyro_with_status(imu, t0, t1)[0]


def pairs_at_dt(t, dt, tol=0.3):
    """在时间序列上取固定基线 dt 的配对 (i, j)，j 时刻最接近 t_i+dt。"""
    n = len(t)
    idx = np.searchsorted(t, t + dt)
    cand = np.clip(idx, 1, n - 1)
    alt = cand - 1
    use_alt = np.abs(t[alt] - (t + dt)) < np.abs(t[cand] - (t + dt))
    j = np.where(use_alt, alt, cand)
    ok = (j > np.arange(n)) & (np.abs(t[j] - t - dt) <= tol * dt)
    i = np.where(ok)[0]
    return i, j[i]


def fit_const_rot(a_vec, b_vec):
    """Kabsch：最小化 Σ‖R a_i − b_i‖²，R 把 IMU 区间旋转向量对齐到 odom 区间旋转向量。"""
    if len(a_vec) < 10:
        return np.eye(3)
    C = b_vec.T @ a_vec
    U, _, Vt = np.linalg.svd(C)
    d = np.sign(np.linalg.det(U @ Vt))
    return U @ np.diag([1.0, 1.0, d]) @ Vt


def _rot_stats(e, tag):
    """e: (N,3) 弧度误差（已去常值）。返回 dict 并打印。"""
    if len(e) == 0:
        print('    旋转 %s: 无可用样本' % tag)
        return None
    n = np.linalg.norm(e, axis=1)
    ez = np.abs(e[:, 2])
    d = dict(n=len(e), rms=float(np.degrees(np.sqrt(np.mean(n ** 2)))),
             med=float(np.degrees(np.median(n))),
             p90=float(np.degrees(np.percentile(n, 90))),
             yaw_rms=float(np.degrees(np.sqrt(np.mean(ez ** 2)))),
             yaw_med=float(np.degrees(np.median(ez))),
             yaw_p90=float(np.degrees(np.percentile(ez, 90))),
             yaw_component='reference-frame z component of the fitted interval rotation-error log; not world-frame heading')
    print('    %s n=%4d  |e| RMS=%.4f° 中位=%.4f° P90=%.4f°   |e_z|(参考系 z) RMS=%.4f° 中位=%.4f° P90=%.4f°' %
          (tag, d['n'], d['rms'], d['med'], d['p90'], d['yaw_rms'], d['yaw_med'], d['yaw_p90']))
    return d


def gt_has_attitude(gt):
    """只检查姿态四元数是否变化；恒定 (0,0,0,1) 表示无姿态 GT。"""
    return (gt is not None and gt.shape[1] >= 8 and len(gt) > 2 and
            float(np.std(gt[:, 4:8], axis=0).max()) > 1e-4)


def rotation_interval_rpe(label, est, gt, imu, dts,
                          scan_offsets=(-0.02, -0.01, 0.0, 0.01, 0.02),
                          return_report=False):
    """区间旋转误差：est 自身区间旋转 vs 参照（IMU 积分 / GT 姿态）。

    return_report=True 时返回 (旧 best_rms_deg, JSON 可序列化的摘要)；
    默认仍只返回 best_rms_deg，保持旧调用接口。
    """
    t = est[:, 0]
    R = np.array([quat_to_rot(q) for q in est[:, 4:8]])
    print('%-28s 旋转区间 RPE' % label)
    best = 0.0
    gt_has_att = gt_has_attitude(gt)
    report = dict(gt_attitude_available=bool(gt_has_att),
                  no_attitude_gt=bool(not gt_has_att),
                  attitude_ate_computed=False,
                  imu_reference_available=imu is not None,
                  scan_offsets_s=[float(x) for x in scan_offsets],
                  baselines=[])
    for dt in dts:
        entry = dict(target_dt_s=float(dt), imu=None, gt=None, time_offset_scan=[])
        i, j = pairs_at_dt(t, dt)
        if len(i) < 20:
            print('    Δt=%.2f s: 配对过少(%d)' % (dt, len(i)))
            entry['reason'] = 'too few interval pairs: %d' % len(i)
            report['baselines'].append(entry)
            continue
        dRe = np.array([log_so3(R[ii].T @ R[jj]) for ii, jj in zip(i, j)])
        if imu is not None:
            integration = [integrate_gyro_with_status(imu, t[ii], t[jj])
                           for ii, jj in zip(i, j)]
            dRi = [value for value, _ in integration]
            reasons = {}
            for _, reason in integration:
                reasons[reason] = reasons.get(reason, 0) + 1
            keep = np.array([x is not None for x in dRi])
            entry['imu_integration'] = dict(
                max_internal_gap_s=0.05, rejected_reason_counts=reasons,
                semantics='the entire interval is rejected if any internal gap exceeds the threshold')
            if keep.sum() < 20:
                print('    Δt=%.2f s: IMU 可用区间过少' % dt)
                entry['imu'] = dict(n_pairs=int(keep.sum()), reason='too few valid IMU intervals')
                report['baselines'].append(entry)
                continue
            vi = np.array([log_so3(x) for x, k in zip(dRi, keep) if k])
            ve = dRe[keep]
            Ra = fit_const_rot(vi, ve)
            ang = np.degrees(np.linalg.norm(log_so3(Ra)))
            e0 = np.array([log_so3(exp_so3(a).T @ exp_so3(b)) for a, b in zip(vi, ve)])
            e = np.array([log_so3(exp_so3(Ra @ a).T @ exp_so3(b)) for a, b in zip(vi, ve)])
            e = e - np.median(e, axis=0)         # 逐轴去中位：陀螺零偏 + 常值轴偏差
            unfitted_rms = float(np.degrees(np.sqrt(np.mean(np.linalg.norm(e0, axis=1) ** 2))))
            print('  Δt=%.2f s  IMU↔odom 常值旋转 %.3f°（未拟合 |e| RMS %.4f°）' %
                  (dt, ang, unfitted_rms))
            st = _rot_stats(e, 'IMU 参照')
            entry['imu'] = dict(n_pairs=int(keep.sum()),
                                fit_constant_rotation_angle_deg=float(ang),
                                unfitted_rms_deg=unfitted_rms, stats=st)
            if st:
                best = max(best, st['rms'])
            # 时间偏移扫描：δ 同时平移两端，看误差谷底在哪（时钟错位会伪装成旋转误差）
            scan = []
            for off in scan_offsets:
                dRo = [integrate_gyro_with_status(
                    imu, t[ii] + off, t[jj] + off)[0] for ii, jj in zip(i, j)]
                kp = np.array([x is not None for x in dRo])
                if kp.sum() < 20:
                    scan.append((off, float('nan')))
                    continue
                vo = np.array([log_so3(x) for x, k in zip(dRo, kp) if k])
                eo = np.array([log_so3(exp_so3(a).T @ exp_so3(b)) for a, b in zip(vo, dRe[kp])])
                eo = eo - np.median(eo, axis=0)
                scan.append((off, float(np.degrees(np.median(np.linalg.norm(eo, axis=1))))))
            entry['time_offset_scan'] = [
                dict(offset_s=float(o), median_error_deg=float(v)) for o, v in scan]
            print('    时间偏移扫描(中位°, δ=秒): ' +
                  '  '.join('%+.3f:%.3f' % (o, v) for o, v in scan))
        if gt_has_att:
            tg, Rg = gt[:, 0], np.array([quat_to_rot(q) for q in gt[:, 4:8]])
            # GT 姿态按最近样本（GT 通常 100 Hz，与 odom 采样不同步；间隔 >20 ms 的配对丢弃）
            jj = np.searchsorted(tg, t[j])
            okj = (jj > 0) & (jj < len(tg)) & (np.abs(tg[np.clip(jj, 0, len(tg) - 1)] - t[j]) < 0.02)
            ii = np.searchsorted(tg, t[i])
            oki = (ii > 0) & (ii < len(tg)) & (np.abs(tg[np.clip(ii, 0, len(tg) - 1)] - t[i]) < 0.02)
            keep = okj & oki
            if keep.sum() >= 20:
                dRg = np.array([log_so3(Rg[a].T @ Rg[b]) for a, b in
                                zip(ii[keep], jj[keep])])
                eg = np.array([log_so3(exp_so3(a).T @ exp_so3(b)) for a, b in
                               zip(dRg, dRe[keep])])
                eg = eg - np.median(eg, axis=0)
                st = _rot_stats(eg, 'GT 参照')
                entry['gt'] = dict(n_pairs=int(keep.sum()), stats=st)
            else:
                entry['gt'] = dict(n_pairs=int(keep.sum()), reason='too few valid GT attitude pairs')
        report['baselines'].append(entry)
    imu_rms_values = [baseline['imu']['stats']['rms']
                      for baseline in report['baselines']
                      if baseline.get('imu') and baseline['imu'].get('stats')]
    report['best_imu_rms_deg'] = max(imu_rms_values) if imu_rms_values else None
    if return_report:
        return best, report
    return best


def _time_range_s(t):
    if t is None or len(t) == 0:
        return None
    return dict(start_s=float(t[0]), end_s=float(t[-1]),
                duration_s=float(t[-1] - t[0]))


def _vector_stats(err):
    """err 为每样本非负标量（米）。"""
    err = np.asarray(err, dtype=float)
    if len(err) == 0:
        return dict(n=0, rmse_m=None, median_m=None, p95_m=None, max_m=None)
    return dict(n=int(len(err)),
                rmse_m=float(np.sqrt(np.mean(err ** 2))),
                median_m=float(np.median(err)),
                p95_m=float(np.percentile(err, 95)),
                max_m=float(err.max()))


def _five_ate_segments(te, err):
    """严格沿用旧 evaluate() 的五段边界和每段 >5 个样本要求。"""
    span = te[-1] - te[0]
    qs = []
    details = []
    for k in range(5):
        upper = te[0] + (k + 1) * span / 5
        m = ((te >= te[0] + k * span / 5) &
             ((te <= upper) if k == 4 else (te < upper)))
        value = float(np.sqrt(np.mean(err[m] ** 2))) if m.sum() > 5 else float('nan')
        qs.append(value)
        details.append(dict(index=k, start_fraction=k / 5.0, end_fraction=(k + 1) / 5.0,
                            n=int(m.sum()), rmse_m=value))
    return qs, details


def fixed_window_pairs(t, target_dt_s, tolerance_s=DEFAULT_RPE_TOL_S):
    """为每个 t_i 找最接近 t_i+target_dt_s 的 t_j。

    与旧旋转 RPE 的 pairs_at_dt 不同，这里默认只允许 ±0.1 s 的目标时间差，
    不允许 30% 基线偏差；返回的 (i,j) 可同时索引估计和 GT 的关联数组。
    """
    t = np.asarray(t, dtype=float)
    target_dt_s = float(target_dt_s)
    tolerance_s = float(tolerance_s)
    if target_dt_s <= 0:
        raise ValueError('RPE 窗口必须为正数: %s' % target_dt_s)
    if tolerance_s < 0:
        raise ValueError('RPE 时间容差不能为负: %s' % tolerance_s)
    n = len(t)
    if n < 2:
        return np.empty(0, dtype=int), np.empty(0, dtype=int)
    idx = np.searchsorted(t, t + target_dt_s)
    cand = np.clip(idx, 1, n - 1)
    alt = cand - 1
    use_alt = np.abs(t[alt] - (t + target_dt_s)) < np.abs(t[cand] - (t + target_dt_s))
    j = np.where(use_alt, alt, cand)
    actual_dt = t[j] - t
    ok = (j > np.arange(n)) & (np.abs(actual_dt - target_dt_s) <= tolerance_s)
    i = np.where(ok)[0]
    return i, j[i]


def compute_translational_rpe(t, pe_aligned, pg, target_dts=DEFAULT_RPE_DTS,
                               tolerance_s=DEFAULT_RPE_TOL_S):
    """同一组时间对、同一 SE(3) 对齐后的平移 RPE。

    pe_aligned 必须已经用 ATE 的 R,t 对齐；pg 是相同估计时刻的插值 GT。
    误差向量为 (pe_a[j]-pe_a[i]) - (pg[j]-pg[i])，在 GT/对齐世界系中，
    因此它是 aligned translational RPE，不是无对齐漂移或旋转 RPE。
    """
    t = np.asarray(t, dtype=float)
    pe_aligned = np.asarray(pe_aligned, dtype=float)
    pg = np.asarray(pg, dtype=float)
    if isinstance(target_dts, (int, float)):
        target_dts = [float(target_dts)]
    output = []
    for dt in target_dts:
        i, j = fixed_window_pairs(t, dt, tolerance_s)
        if len(i):
            dp_est = pe_aligned[j] - pe_aligned[i]
            dp_gt = pg[j] - pg[i]
            error_vectors = dp_est - dp_gt
            errors = np.linalg.norm(error_vectors, axis=1)
            actual_dt = t[j] - t[i]
            stats = _vector_stats(errors)
            stats.update(
                target_dt_s=float(dt), tolerance_s=float(tolerance_s),
                metric='aligned_translational_rpe',
                error_definition='norm((Pe_aligned_j-Pe_aligned_i)-(Pg_j-Pg_i))',
                alignment='same full-trajectory scale-1 SE(3) as ATE; translation cancels in deltas',
                same_associated_times_for_est_and_gt=True,
                same_estimated_prism_compensation_as_ate=True,
                gt_is_prism_no_extra_offset=True, same_ate_se3=True,
                actual_dt_range_s=[float(actual_dt.min()), float(actual_dt.max())],
                actual_dt_mean_s=float(actual_dt.mean()),
                pair_fraction_of_ate_samples=float(len(i) / len(t)))
        else:
            error_vectors = np.empty((0, 3))
            errors = np.empty(0)
            actual_dt = np.empty(0)
            stats = _vector_stats(errors)
            stats.update(
                target_dt_s=float(dt), tolerance_s=float(tolerance_s),
                metric='aligned_translational_rpe',
                error_definition='norm((Pe_aligned_j-Pe_aligned_i)-(Pg_j-Pg_i))',
                alignment='same full-trajectory scale-1 SE(3) as ATE; translation cancels in deltas',
                same_associated_times_for_est_and_gt=True,
                same_estimated_prism_compensation_as_ate=True,
                gt_is_prism_no_extra_offset=True, same_ate_se3=True,
                actual_dt_range_s=None, actual_dt_mean_s=None,
                pair_fraction_of_ate_samples=0.0)
        output.append(dict(summary=stats, i=i, j=j, actual_dt=actual_dt,
                           error_vectors=error_vectors, errors=errors))
    return output


def _base_report(label, gt, metadata=None):
    has_att = gt_has_attitude(gt)
    report = dict(
        label=str(label), valid=False, n=0,
        gt_has_attitude=bool(has_att), no_attitude_gt=bool(not has_att),
        attitude_ate_computed=False,
        attitude_gt_note=('GT attitude columns vary; rotation GT channel may be available.'
                           if has_att else
                           'NTU Leica GT has no attitude; no attitude ATE is computed.'),
        body_to_prism=dict(vector_m=T_B_PRISM.tolist(),
                           formula='p_prism = p_body + R_body * t_body_prism',
                           frame='body/IMU orientation used by estimated TUM/odom'),
        gt_association=dict(method='linear interpolation between bracketing GT samples',
                            max_each_side_gap_s=MAX_GAP_S,
                            official_combteeth=True),
        input=dict(metadata or {}))
    return report


def unavailable_evaluation(label, gt, reason, metadata=None):
    """轨迹缺失等无法评估情况的可序列化记录（不让单序列缺失去静默消失）。"""
    report = _base_report(label, gt, metadata)
    report.update(
        reason=str(reason), n_est_samples=None, n_gt_samples=int(len(gt)),
        time_ranges_s=dict(estimate_input=None, gt_input=_time_range_s(gt[:, 0]),
                           associated_evaluate=None),
        coverage=dict(n_est=None, n_associated=0, rejected_est=None,
                      coverage_of_est=None, evaluated_span_s=None,
                      evaluated_span_over_est_input_span=None),
        ate=None, alignment=None, rpe=[], rotation=None)
    report['gt_association'].update(n_associated=0, rejected_est_samples=None,
                                    coverage_of_est=None)
    return dict(label=label, valid=False, n=0, err=np.empty(0), t=np.empty(0),
                pe=np.empty((0, 3)), pg=np.empty((0, 3)), qs=[float('nan')] * 5,
                ate=float('nan'), rot_rms=None, report=report, rpe_details=[])


def evaluate_trajectory(label, est, gt, imu=None, rot_dts=None,
                        rpe_dts=DEFAULT_RPE_DTS, rpe_tol_s=DEFAULT_RPE_TOL_S,
                        metadata=None, allow_endpoint_extrapolation=True):
    """可导入的完整评估入口。

    参数
    ----
    est : (N,8) [t,x,y,z,qx,qy,qz,qw]，调用前可按需整体平移 t。
    gt  : (M,8) 同上；位置为 Leica 棱镜位置。
    rpe_dts : 固定平移 RPE 目标窗口，默认 (10,30) 秒。
    rpe_tol_s : RPE 端点匹配的最大 |actual_dt-target_dt|，默认 0.1 秒。
    metadata : 写入 JSON 的输入路径、topic、time shift 等可复现信息。

    返回内部数组和 report。有效样本不足 20 时 valid=False，不做 SE(3)；
    这与旧 evaluate() 返回 None 的行为分开，以便 JSON 保留失败序列及覆盖率。
    """
    est = np.asarray(est, dtype=float)
    gt = np.asarray(gt, dtype=float)
    if est.ndim != 2 or est.shape[1] < 8:
        raise ValueError('est 必须为 (N,8) TUM/odom 数组')
    if gt.ndim != 2 or gt.shape[1] < 4:
        raise ValueError('gt 必须至少包含 [t,x,y,z]')

    t = est[:, 0]
    p = est[:, 1:4].copy()
    prism_offsets = np.empty_like(p)
    # 1) 体->棱镜补偿（用估计自身的姿态）；逐样本公式与旧实现相同。
    for i in range(len(p)):
        prism_offsets[i] = quat_to_rot(est[i, 4:8]) @ T_B_PRISM
        p[i] += prism_offsets[i]
    # 2) 重采样到估计时刻：官方双侧 <=0.1 s 门限不变。
    pg_all, ok = interp_gt_at(gt, t, allow_endpoint_extrapolation)
    _, historical_ok = interp_gt_at(gt, t, True)
    gt_outside = (t < gt[0, 0]) | (t > gt[-1, 0])
    exact_gt_endpoint = (t == gt[0, 0]) | (t == gt[-1, 0])
    endpoint_audit = dict(
        gt_closed_time_range_s=[float(gt[0, 0]), float(gt[-1, 0])],
        accepted_exact_gt_endpoint_samples=int((ok & exact_gt_endpoint).sum()),
        accepted_outside_gt_extrapolation_samples=int((ok & gt_outside).sum()),
        rejected_outside_gt_samples=int((~ok & gt_outside).sum()),
        newly_rejected_vs_historical_protocol=int((historical_ok & ~ok).sum()),
        newly_rejected_outside_gt_extrapolation_samples=int((historical_ok & ~ok & gt_outside).sum()),
        exact_endpoint_semantics='t_est == GT first/last timestamp is interpolation at w=0/1, not extrapolation')
    n_assoc = int(ok.sum())
    report = _base_report(label, gt, metadata)
    report['n_est_samples'] = int(len(t))
    report['n_gt_samples'] = int(len(gt))
    report['time_ranges_s'] = dict(estimate_input=_time_range_s(t),
                                   gt_input=_time_range_s(gt[:, 0]),
                                   associated_evaluate=None)
    report['gt_association'].update(
        n_associated=n_assoc, rejected_est_samples=int(len(t) - n_assoc),
        coverage_of_est=float(n_assoc / len(t)) if len(t) else None,
        endpoint_extrapolation_allowed=bool(allow_endpoint_extrapolation),
        endpoint_audit=endpoint_audit,
        interpolation_semantics=('adjacent-GT linear fit with clipped end brackets; '
                                  'accepted w may be outside [0,1] at first/last sample'
                                  if allow_endpoint_extrapolation else
                                  'strict bracketing: t_lo <= t_est <= t_hi; no extrapolation'))

    if n_assoc < MIN_ATE_SAMPLES:
        print('%-28s 可用样本太少(%d)，真值与估计时间不重叠？' % (label, n_assoc))
        report['valid'] = False
        report['reason'] = 'associated samples %d < minimum %d for SE(3) ATE' % (
            n_assoc, MIN_ATE_SAMPLES)
        report['n'] = n_assoc
        report['coverage'] = dict(
            n_est=len(t), n_associated=n_assoc, rejected_est=len(t) - n_assoc,
            coverage_of_est=float(n_assoc / len(t)) if len(t) else None,
            evaluated_span_s=None, evaluated_span_over_est_input_span=None)
        report['ate'] = None
        report['alignment'] = None
        report['rpe'] = []
        report['rotation'] = None
        return dict(label=label, valid=False, n=n_assoc, err=np.empty(0),
                    t=t[ok], pe=p[ok], pg=pg_all[ok], qs=[float('nan')] * 5,
                    ate=float('nan'), rot_rms=None, report=report, rpe_details=[],
                    prism_offsets=prism_offsets, associated_mask=ok)

    pe, pg = p[ok], pg_all[ok]
    te = t[ok]
    # 3) SE(3) 对齐：无尺度 Umeyama，公式和方向不变。
    R, tr = umeyama_se3(pe, pg)
    pe_a = (R @ pe.T).T + tr
    error_vectors = pe_a - pg
    err = np.linalg.norm(error_vectors, axis=1)
    # 4) 指标与五段 RMSE。
    ate = float(np.sqrt(np.mean(err ** 2)))
    span = float(te[-1] - te[0])
    qs, segment_details = _five_ate_segments(te, err)
    stats = _vector_stats(err)
    stats.update(five_segment_rmse_m=qs, five_segments=segment_details,
                 evaluated_span_s=span)
    print('%-28s n=%5d  ATE(RMSE)=%7.3f m  中位=%6.3f  P95=%7.3f  最大=%8.3f' %
          (label, len(err), ate, np.median(err), np.percentile(err, 95), err.max()))
    print('    分段时间 ATE(m): ' + ' '.join('%.0f-%.0f%%:%7.3f' % (k * 20, (k + 1) * 20, v)
                                        for k, v in enumerate(qs)) +
          '   [总时长 %.0f s]' % span)

    rpe_details = compute_translational_rpe(te, pe_a, pg, rpe_dts, rpe_tol_s)
    for item in rpe_details:
        s = item['summary']
        if s['n']:
            print('    aligned translational RPE Δt=%4.1f s n=%4d  RMSE=%7.3f m' %
                  (s['target_dt_s'], s['n'], s['rmse_m']))
        else:
            print('    aligned translational RPE Δt=%4.1f s: 无可用配对' %
                  s['target_dt_s'])

    # 5) 旋转通道（位置 ATE 对旋转不敏感，必须单独量）。
    rot, rot_report = rotation_interval_rpe(
        label, est, gt, imu, rot_dts or [0.1], return_report=True)

    report.update(
        valid=True, n=int(len(err)),
        time_ranges_s=dict(estimate_input=_time_range_s(t),
                           gt_input=_time_range_s(gt[:, 0]),
                           associated_evaluate=_time_range_s(te)),
        coverage=dict(n_est=len(t), n_associated=len(err),
                      rejected_est=len(t) - len(err),
                      coverage_of_est=float(len(err) / len(t)),
                      evaluated_span_s=span,
                      evaluated_span_over_est_input_span=(
                          float(span / (t[-1] - t[0])) if t[-1] > t[0] else None)),
        ate=stats,
        alignment=dict(type='Umeyama SE(3), scale fixed to 1',
                       direction='p_gt ≈ R @ p_prism_est + t',
                       R_row_major=R.tolist(), t_m=tr.tolist(),
                       T_est_prism_to_gt=np.vstack((
                           np.hstack((R, tr[:, None])), [0.0, 0.0, 0.0, 1.0])).tolist()),
        rpe=[item['summary'] for item in rpe_details],
        rotation=rot_report)
    report['gt_association'].update(
        n_associated=len(err), rejected_est_samples=len(t) - len(err),
        coverage_of_est=float(len(err) / len(t)))
    return dict(label=label, valid=True, n=len(err), ate=ate, err=err,
                error_vectors=error_vectors, t=te, pe=pe_a, pg=pg, qs=qs,
                rot_rms=rot, rot_report=rot_report, R=R, tr=tr,
                report=report, rpe_details=rpe_details,
                prism_offsets=prism_offsets, associated_mask=ok,
                est=est, raw_prism=p)


def evaluate(label, est, gt, imu=None, rot_dts=None):
    """旧入口：保留原返回字段；有效样本不足时仍返回 None。"""
    r = evaluate_trajectory(label, est, gt, imu=imu, rot_dts=rot_dts)
    if not r['valid']:
        return None
    return dict(label=label, ate=r['ate'], err=r['err'], t=r['t'],
                pe=r['pe'], pg=r['pg'], qs=r['qs'], rot_rms=r['rot_rms'])


def _json_safe(value):
    """numpy 标量/数组与 NaN 的确定性 JSON 转换；非有限统计写 null。"""
    if isinstance(value, dict):
        return {str(k): _json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(v) for v in value]
    if isinstance(value, np.ndarray):
        return _json_safe(value.tolist())
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (np.floating, float)):
        value = float(value)
        return value if math.isfinite(value) else None
    if isinstance(value, (np.bool_, bool)):
        return bool(value)
    if isinstance(value, os.PathLike):
        return os.fspath(value)
    return value


def build_json_report(gt_path, gt, results, rpe_dts=DEFAULT_RPE_DTS,
                      rpe_tol_s=DEFAULT_RPE_TOL_S):
    has_att = gt_has_attitude(gt)
    return {
        'schema_version': 'ntu_odom_vs_gt.v1',
        'gt': dict(path=os.fspath(gt_path), n=int(len(gt)),
                   time_range_s=_time_range_s(gt[:, 0]),
                   has_attitude=bool(has_att), no_attitude=bool(not has_att)),
        'protocols': {
            'position_ate': {
                'prism_compensation': 'p_prism=p_body+R_body*t_body_prism',
                't_body_prism_m': T_B_PRISM.tolist(),
                'association_max_each_side_gap_s': MAX_GAP_S,
                'association_interpolation': 'linear GT position interpolation at each estimate time',
                'alignment': 'scale-1 SE(3) Umeyama on associated prism positions',
                'segments': 'five equal fractions of associated time span; RMSE needs n>5'},
            'translational_rpe': {
                'target_dt_s': [float(x) for x in rpe_dts],
                'match_tolerance_s': float(rpe_tol_s),
                'same_associated_times_for_est_and_gt': True,
                'same_estimated_prism_compensation_as_ate': True,
                'gt_is_prism_no_extra_offset': True,
                'same_ate_se3_for_estimated_positions': True,
                'metric': 'aligned translational RPE RMSE (m)',
                'not_unaligned_drift': True,
                'not_rotational_rpe': True},
            'rotation': {
                'primary_short_interval_metric': '0.1 s interval rotation RPE when --rot-dt includes 0.1',
                'required_statistics_deg': ['median', 'rms', 'p90', 'yaw_median', 'yaw_rms', 'yaw_p90'],
                'yaw_semantics': 'absolute z component in the fitted rotation-error reference frame; not world heading',
                'imu_integrity': 'reject the whole interval if any internal gyro gap exceeds 0.05 s',
                'imu_reference_only_when_available': True,
                'attitude_ate_computed': False,
                'note': ('No attitude ATE is computed. GT attitude, if present, is used only '
                         'for interval rotation RPE; otherwise IMU integration is the reference.')}},
        'notes': [
            'ATE is after full-associated-trajectory scale-1 SE(3) alignment; not unaligned drift.',
            'RPE is aligned translational RPE at the reported actual time pairs, not attitude RPE.',
            'Coverage uses all loaded estimate samples as denominator; evaluated time range is reported separately.'],
        'sequences': [r['report'] for r in results]}


def write_json_report(path, report):
    parent = os.path.dirname(os.path.abspath(os.fspath(path)))
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(_json_safe(report), f, ensure_ascii=False, indent=2,
                  sort_keys=True, allow_nan=False)
        f.write('\n')


def write_samples_csv(path, results):
    """写 ATE 关联点和每个 RPE 时间对的逐样本三维误差/范数。"""
    parent = os.path.dirname(os.path.abspath(os.fspath(path)))
    if parent:
        os.makedirs(parent, exist_ok=True)
    fields = [
        'label', 'kind', 'target_dt_s', 'i', 'j', 't_i_s', 't_j_s', 'dt_s',
        'error_m', 'error_x_m', 'error_y_m', 'error_z_m',
        'est_aligned_i_x_m', 'est_aligned_i_y_m', 'est_aligned_i_z_m',
        'gt_i_x_m', 'gt_i_y_m', 'gt_i_z_m',
        'est_aligned_j_x_m', 'est_aligned_j_y_m', 'est_aligned_j_z_m',
        'gt_j_x_m', 'gt_j_y_m', 'gt_j_z_m']

    def num(x):
        if x is None or not np.isfinite(x):
            return ''
        return repr(float(x))

    with open(path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for r in results:
            if not r.get('valid'):
                continue
            label = r['label']
            t, pe, pg = r['t'], r['pe'], r['pg']

            def row_base(kind):
                return dict(label=label, kind=kind)

            for k in range(len(t)):
                e = r['error_vectors'][k]
                row = row_base('ate')
                row.update(i=k, j='', t_i_s=num(t[k]), t_j_s='', dt_s='',
                           error_m=num(np.linalg.norm(e)),
                           error_x_m=num(e[0]), error_y_m=num(e[1]), error_z_m=num(e[2]))
                for prefix, p in (('est_aligned_i', pe[k]), ('gt_i', pg[k])):
                    for axis in range(3):
                        row['%s_%s_m' % (prefix, 'xyz'[axis])] = num(p[axis])
                writer.writerow(row)
            for item in r.get('rpe_details', []):
                dt = item['summary']['target_dt_s']
                for pair_k, (i, j) in enumerate(zip(item['i'], item['j'])):
                    e = item['error_vectors'][pair_k]
                    row = row_base('rpe')
                    row.update(target_dt_s=num(dt), i=int(i), j=int(j),
                               t_i_s=num(t[i]), t_j_s=num(t[j]),
                               dt_s=num(item['actual_dt'][pair_k]),
                               error_m=num(item['errors'][pair_k]),
                               error_x_m=num(e[0]), error_y_m=num(e[1]),
                               error_z_m=num(e[2]))
                    for prefix, p in (('est_aligned_i', pe[i]), ('gt_i', pg[i]),
                                      ('est_aligned_j', pe[j]), ('gt_j', pg[j])):
                        for axis in range(3):
                            row['%s_%s_m' % (prefix, 'xyz'[axis])] = num(p[axis])
                    writer.writerow(row)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--gt', required=True)
    ap.add_argument('--bag', action='append', required=True)
    ap.add_argument('--topic', action='append', default=[])
    ap.add_argument('--label', action='append', default=[])
    ap.add_argument('--time-source', default='header', choices=['header', 'bag'])
    # 官方 FAST-LIVO2 用 rclcpp::now() 给 odom 打时间戳（墙钟），与 bag 内数据时间不同源。
    # auto = 把估计的首个时刻平移到真值首个时刻；也可直接给常数偏移（秒，加到估计时间上）。
    ap.add_argument('--time-shift', default='')
    ap.add_argument('--out', default='')
    ap.add_argument('--json-out', default='', help='机器可读 ATE/RPE/覆盖/对齐 JSON')
    ap.add_argument('--samples-out', default='', help='逐样本 ATE/RPE 误差 CSV')
    ap.add_argument('--rpe-dt', default='10,30',
                    help='固定平移 RPE 窗口（秒，逗号分隔；默认 10,30）')
    ap.add_argument('--rpe-tol', type=float, default=DEFAULT_RPE_TOL_S,
                    help='RPE 端点时间差相对目标窗口的最大偏差（秒，默认 0.1）')
    ap.add_argument('--strict-gt-bracket', action='store_true',
                    help='reject estimates outside first/last GT interval; no endpoint extrapolation')
    # 旋转通道：真值无姿态时用陀螺积分做参照
    ap.add_argument('--imu-bag', default='', help='IMU 所在 bag 目录（默认与第一个 --bag 相同）')
    ap.add_argument('--imu-topic', default='', help='如 /imu/imu；留空则跳过旋转通道')
    ap.add_argument('--rot-dt', default='0.1', help='旋转区间基线（秒，逗号分隔）')
    a = ap.parse_args()

    if len(a.topic) < len(a.bag):
        a.topic += ['/lio/odom'] * (len(a.bag) - len(a.topic))
    gt = load_gt(a.gt)
    imu = None
    if a.imu_topic:
        imu = load_imu(a.imu_bag or a.bag[0], a.imu_topic)
        if imu is None:
            print('  IMU 载入失败，旋转通道跳过')
    rot_dts = [float(x) for x in a.rot_dt.split(',') if x.strip()]
    rpe_dts = [float(x) for x in a.rpe_dt.split(',') if x.strip()]
    res = []
    for i, bag in enumerate(a.bag):
        lab = a.label[i] if i < len(a.label) else '%s %s' % (os.path.basename(bag), a.topic[i])
        metadata = dict(bag=os.fspath(bag), topic=a.topic[i],
                        time_source=a.time_source,
                        requested_time_shift=a.time_shift or '0',
                        imu_bag=(a.imu_bag or a.bag[0]) if a.imu_topic else '',
                        imu_topic=a.imu_topic,
                        rot_dts_s=rot_dts)
        est = load_odom(bag, a.topic[i], a.time_source)
        if est is None:
            res.append(unavailable_evaluation(
                lab, gt, 'estimate trajectory missing, unreadable, or has fewer than 10 samples',
                metadata))
            continue
        shift = 0.0
        if a.time_shift:
            shift = gt[0, 0] - est[0, 0] if a.time_shift == 'auto' else float(a.time_shift)
            est[:, 0] += shift
            print('  时间平移 %+.3f s（对齐到真值基准）' % shift)
        metadata['applied_time_shift_s'] = float(shift)
        # 时间基准对齐：真值与 odom 的 ns 时钟同源，但 header 可能有常数偏差
        r = evaluate_trajectory(lab, est, gt, imu, rot_dts,
                                rpe_dts=rpe_dts, rpe_tol_s=a.rpe_tol,
                                metadata=metadata,
                                allow_endpoint_extrapolation=not a.strict_gt_bracket)
        res.append(r)

    if a.json_out:
        report = build_json_report(a.gt, gt, res, rpe_dts=rpe_dts,
                                   rpe_tol_s=a.rpe_tol)
        write_json_report(a.json_out, report)
        print('JSON 已保存:', a.json_out)
    if a.samples_out:
        write_samples_csv(a.samples_out, res)
        print('逐样本误差已保存:', a.samples_out)

    valid_res = [r for r in res if r.get('valid')]
    if a.out and valid_res:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(1, 2, figsize=(15, 6))
        for r in valid_res:
            axes[0].plot(r['t'] - r['t'][0], r['err'], lw=1.0, label='%s ATE=%.2f m' % (r['label'], r['ate']))
            axes[1].plot(r['pg'][:, 0], r['pg'][:, 1], lw=1.2, alpha=0.5, label='GT')
            axes[1].plot(r['pe'][:, 0], r['pe'][:, 1], lw=1.0, alpha=0.8, label=r['label'])
        axes[0].set_xlabel('elapsed (s)')
        axes[0].set_ylabel('position error after SE(3) align (m)')
        axes[0].legend(fontsize=8)
        axes[0].grid(alpha=0.3)
        axes[1].set_aspect('equal')
        axes[1].legend(fontsize=8)
        axes[1].grid(alpha=0.3)
        axes[1].set_title('trajectory (x-y), SE(3)-aligned to GT')
        fig.tight_layout()
        fig.savefig(a.out, dpi=120)
        print('图已保存:', a.out)


if __name__ == '__main__':
    main()
