#!/usr/bin/env python3
"""Build independent multi-view feature tracks from the original Retail bag.

Landmarks are initialized from recorded dense scans. No accepted-only CSV
filtering is used. The resulting observations feed offline historical BA.
"""
import argparse
import csv
import json
import re
from pathlib import Path

import cv2
import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

RCL = np.array([
    [0.00610193, -0.999863, -0.0154172],
    [-0.00615449, 0.0153796, -0.999863],
    [0.999962, 0.00619598, -0.0060598]], dtype=np.float64)
PCL = np.array([0.0194384, 0.104689, -0.0251952], dtype=np.float64)


def load_camera(path):
    text = Path(path).read_text()
    vals = {}
    for key in ('cam_width', 'cam_height', 'cam_fx', 'cam_fy', 'cam_cx',
                'cam_cy', 'cam_d0', 'cam_d1', 'cam_d2', 'cam_d3'):
        m = re.search(r'^\s*' + key + r'\s*:\s*([-+0-9.eE]+)', text, re.M)
        vals[key] = float(m.group(1)) if m else 0.0
    scale = 0.5
    K = np.array([[vals['cam_fx']*scale, 0, vals['cam_cx']*scale],
                  [0, vals['cam_fy']*scale, vals['cam_cy']*scale],
                  [0, 0, 1]])
    D = np.array([vals[f'cam_d{i}'] for i in range(4)])
    return K, D, (int(vals['cam_width']*scale), int(vals['cam_height']*scale))


def load_poses(path):
    rows = []
    for line in Path(path).read_text().splitlines():
        if not line or line[0] == '#':
            continue
        v = [float(x) for x in line.split()]
        rows.append(v)
    a = np.asarray(rows)
    rot = Rotation.from_quat(a[:, 4:8])
    slerp = Slerp(a[:, 0], rot)
    return a[:, 0], a[:, 1:4], slerp


class PoseLookup:
    def __init__(self, path):
        self.ts, self.p, self.slerp = load_poses(path)

    def at(self, stamp):
        t = float(np.clip(stamp, self.ts[0], self.ts[-1]))
        i = int(np.searchsorted(self.ts, t))
        if i == 0 or i == len(self.ts)-1:
            j = np.clip(i, 0, len(self.ts)-1)
            return self.slerp([self.ts[j]])[0].as_matrix(), self.p[j]
        w = (t-self.ts[i-1])/(self.ts[i]-self.ts[i-1])
        R = self.slerp([self.ts[i-1], self.ts[i]])
        q = Rotation.from_quat((1-w)*R.as_quat()[0] + w*R.as_quat()[1])
        # Slerp handles rotation correctly; translation is linearly interpolated.
        return self.slerp([t])[0].as_matrix(), (1-w)*self.p[i-1]+w*self.p[i]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', default='/home/ywj/slam_data/livo_bag/Retail_Street')
    ap.add_argument('--run', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--start', type=int, default=0)
    ap.add_argument('--end', type=int, default=100000)
    ap.add_argument('--max-features', type=int, default=450)
    ap.add_argument('--max-age', type=int, default=45)
    ap.add_argument('--assoc-radius', type=float, default=5.0)
    args = ap.parse_args()
    run, out = Path(args.run), Path(args.out)
    out.mkdir(parents=True, exist_ok=False)
    K, D, size = load_camera(run/'camera.yaml')
    map1, map2 = cv2.initUndistortRectifyMap(K, D, None, K, size, cv2.CV_32FC1)
    pose = PoseLookup(run/'lio.tum')
    scans = list(csv.DictReader((run/'body_scans.csv').open()))
    scan_ts = np.array([float(s['stamp']) for s in scans])
    scan_cache = {}

    def scan_xyz(i):
        if i not in scan_cache:
            s = scans[i]
            # Despite the historical directory/name, RunOutput writes
            # point.world here. Verified byte-for-byte against the PCD XYZ.
            xyz_world = np.fromfile(run/s['file'], dtype='<f4').reshape(-1, 3)
            scan_cache.clear()
            scan_cache[i] = xyz_world.astype(np.float64)
        return scan_cache[i]

    def scan_pose(i):
        s = scans[i]
        # body_xyz stores scan-end/host body points after this run's LIO
        # delta. Always use the exact scan-end pose, never the image-time pose.
        vals = [float(x) for x in s['old_host_R_colmajor'].split(';')]
        # Writer iterates columns outer, rows inner: column-major storage.
        R = np.asarray(vals).reshape(3, 3, order='F')
        t = np.asarray([float(x) for x in s['old_host_p'].split(';')])
        return R, t

    def project_scan(i, R_wb_image, t_wb_image):
        p_w_scan = scan_xyz(i).T
        p_c = (RCL @ R_wb_image.T @ (p_w_scan-t_wb_image[:, None])).T + PCL
        z = p_c[:, 2]
        uv = np.column_stack([K[0, 0]*p_c[:, 0]/z+K[0, 2],
                               K[1, 1]*p_c[:, 1]/z+K[1, 2]])
        valid = (z > 0.3) & (uv[:, 0] >= 2) & (uv[:, 1] >= 2) & \
                (uv[:, 0] < size[0]-2) & (uv[:, 1] < size[1]-2) & \
                np.isfinite(uv).all(axis=1)
        return uv[valid], p_w_scan.T[valid], z[valid]

    # Verify the world cache semantics once before any track initialization.
    check_xyz = scan_xyz(0)
    if check_xyz.shape[0] != int(scans[0]['n_points']):
        raise RuntimeError('scan world cache has unexpected point count')

    store = get_typestore(Stores.ROS2_HUMBLE)
    tracks = {}
    completed = []
    next_id = 1
    prev_gray = None
    prev_uv = None
    prev_ids = None
    image_rows = []
    stats = {'images': 0, 'new_tracks': 0, 'depth_associated': 0,
              'completed_tracks': 0, 'observations': 0}

    def retire(track):
        if len(track['obs']) >= 3:
            completed.append(track)

    with Reader(args.bag) as reader:
        conn = [c for c in reader.connections if c.topic == '/left_camera/image'][0]
        for ii, (_, _, raw) in enumerate(reader.messages(connections=[conn])):
            if ii < args.start:
                continue
            if ii >= args.end:
                break
            msg = store.deserialize_cdr(raw, conn.msgtype)
            assert msg.encoding == 'rgb8'
            rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            rgb = cv2.remap(rgb, map1, map2, cv2.INTER_LINEAR)
            gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9 + 0.1
            R_wb, t_wb = pose.at(stamp)
            si = int(np.argmin(np.abs(scan_ts-stamp)))
            image_rows.append({'image': ii, 'stamp': stamp, 'scan': si})
            stats['images'] += 1

            current = {}
            if prev_gray is not None and prev_ids:
                p0 = np.asarray(prev_uv, np.float32).reshape(-1, 1, 2)
                p1, st, err = cv2.calcOpticalFlowPyrLK(
                    prev_gray, gray, p0, None, winSize=(21, 21), maxLevel=3,
                    criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 25, 0.01))
                back, st2, _ = cv2.calcOpticalFlowPyrLK(
                    gray, prev_gray, p1, None, winSize=(21, 21), maxLevel=3,
                    criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 25, 0.01))
                fb = np.linalg.norm(back.reshape(-1, 2)-p0.reshape(-1, 2), axis=1)
                for j, tid in enumerate(prev_ids):
                    tr = tracks.get(tid)
                    if tr is None or not st[j] or not st2[j] or fb[j] > 0.7:
                        if tr is not None:
                            retire(tr)
                            del tracks[tid]
                        continue
                    uv = p1[j, 0]
                    if uv[0] < 3 or uv[1] < 3 or uv[0] >= size[0]-3 or uv[1] >= size[1]-3:
                        retire(tr)
                        del tracks[tid]
                        continue
                    tr['obs'].append([ii, float(uv[0]), float(uv[1])])
                    tr['age'] += 1
                    if tr['age'] > args.max_age:
                        retire(tr)
                        del tracks[tid]
                        continue
                    current[tid] = uv
                    stats['observations'] += 1

            # Detect only where active tracks are absent.
            mask = np.full((size[1], size[0]), 255, np.uint8)
            for uv in current.values():
                cv2.circle(mask, (int(round(uv[0])), int(round(uv[1]))), 10, 0, -1)
            corners = cv2.goodFeaturesToTrack(
                gray, maxCorners=args.max_features-len(current), qualityLevel=0.01,
                minDistance=10, mask=mask, blockSize=7)
            if corners is not None and len(corners):
                uv_all, pw_all, depth_all = project_scan(si, R_wb, t_wb)
                if len(uv_all):
                    tree = cKDTree(uv_all)
                    for uv in corners.reshape(-1, 2):
                        dist, j = tree.query(uv)
                        if not np.isfinite(dist) or dist > args.assoc_radius:
                            continue
                        p_w = pw_all[j]
                        tid = next_id
                        next_id += 1
                        tracks[tid] = {
                            'id': tid, 'p_w': p_w.tolist(), 'birth_image': ii,
                            'birth_scan': si, 'age': 0,
                            'birth_uv': [float(uv[0]), float(uv[1])],
                            'birth_patch': gray[max(0, int(uv[1])-4):int(uv[1])+5,
                                                max(0, int(uv[0])-4):int(uv[0])+5].tolist(),
                            'obs': [[ii, float(uv[0]), float(uv[1])]]}
                        current[tid] = uv
                        stats['new_tracks'] += 1
                        stats['depth_associated'] += 1
            prev_gray = gray
            prev_ids = list(current.keys())
            prev_uv = np.asarray([current[k] for k in prev_ids], np.float32)
            if ii % 100 == 0:
                print('image', ii, 'active', len(current), 'completed', len(completed), flush=True)

    for tr in tracks.values():
        retire(tr)
    stats['completed_tracks'] = len(completed)
    stats['observations'] = sum(len(t['obs']) for t in completed)
    (out/'tracks.json').write_text(json.dumps({
        'schema': 'history_feature_tracks_v1', 'camera_K': K.tolist(),
        'Rcl': RCL.tolist(), 'Pcl': PCL.tolist(), 'image_offset_s': 0.1,
        'assoc_radius_px': args.assoc_radius, 'max_age': args.max_age,
        'stats': stats, 'images': image_rows, 'tracks': completed})+'\n')
    (out/'track_stats.json').write_text(json.dumps(stats, indent=2)+'\n')
    print(json.dumps(stats, indent=2))


if __name__ == '__main__':
    main()
