#!/usr/bin/env python3
"""
FAST-LIVO2 输出 → COLMAP text 格式 转换脚本
==============================================
输入:
  1. trajectory (scene_move.txt, TUM 格式)  = camera_init 系下 LiDAR 的位姿
  2. camera_hik.yaml                        = Pinhole 相机内参 + 4 项畸变 (k1 k2 p1 p2)
  3. mid360.yaml                            = LiDAR → Camera 外参 Rcl (3x3 row-major) + Pcl
  4. image_dir                              = 保存的 PNG 图像 (文件名=时间戳)

输出 (COLMAP text 格式, 适用于 OpenMVS/COLMAP):
  colmap_dataset/
    cameras.txt    # 单个相机 (OPENCV 模型)
    images.txt     # 每个图像一行 (qw qx qy qz tx ty tz ...)
    points3D.txt   # 初始为空, 留给 LiDAR 点云或 COLMAP dense
    images/        # 软链到原图像目录

坐标系变换链:
  T_world_cam = T_world_lidar @ T_lidar_cam
  COLMAP 需要 camera→world: inv(T_world_cam) → qvec(qw qx qy qz), tvec(xyz)
"""

import argparse, os, sys, math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
import yaml

def load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f)

def tum_to_T(line):
    """TUM line: ts x y z qx qy qz qw → T (4x4)"""
    parts = line.strip().split()
    if len(parts) < 8:
        return None
    ts = float(parts[0])
    x, y, z = map(float, parts[1:4])
    qx, qy, qz, qw = map(float, parts[4:8])      # TUM: xyzw
    rot = R.from_quat([qx, qy, qz, qw]).as_matrix()
    T = np.eye(4)
    T[:3, :3] = rot
    T[:3, 3]  = [x, y, z]
    return ts, T

def invert_T(T):
    """SE3 逆"""
    Rm = T[:3, :3]; t = T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = Rm.T
    Ti[:3, 3]  = -Rm.T @ t
    return Ti

def T_to_colmap_qvec_tvec(T_cam_world):
    """COLMAP images.txt 格式 (qw qx qy qz tx ty tz)
    其中 T_cam_world 是 camera→world 变换 (把 world 点转到 camera 系)"""
    q = R.from_matrix(T_cam_world[:3, :3]).as_quat()  # xyzw
    qw, qx, qy, qz = q[3], q[0], q[1], q[2]
    tx, ty, tz = T_cam_world[:3, 3]
    return qw, qx, qy, qz, tx, ty, tz

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trajectory",   required=True, help="scene_move.txt")
    ap.add_argument("--camera_yaml",  required=True, help="camera_hik.yaml")
    ap.add_argument("--mid360_yaml",  required=True, help="mid360.yaml (外参)")
    ap.add_argument("--image_dir",    required=True, help="保存的 PNG 目录")
    ap.add_argument("--output",       required=True, help="COLMAP 输出目录")
    ap.add_argument("--stride",       type=int, default=1,
                    help="每隔 N 帧取一张图像 (默认 1 全取)")
    args = ap.parse_args()

    cam_cfg   = load_yaml(args.camera_yaml)
    mid_cfg   = load_yaml(args.mid360_yaml)

    # === 1. 外参 (mid360.yaml 的 Rcl/Pcl 是 T_cam_lidar: X_cam = Rcl @ X_lidar + Pcl) ===
    Rcl = np.array(mid_cfg["extrin_calib"]["Rcl"]).reshape(3, 3)  # 行优先
    Pcl = np.array(mid_cfg["extrin_calib"]["Pcl"])
    # T_lidar_cam 是它的逆 (X_lidar = Rcl^T @ (X_cam - Pcl))
    T_lidar_cam = np.eye(4)
    T_lidar_cam[:3, :3] = Rcl.T
    T_lidar_cam[:3, 3]  = -Rcl.T @ Pcl
    print(f"Lidar→Camera (T_cam_lidar):\n{Rcl}\n{Pcl}")
    print(f"T_lidar_cam (逆):\n{T_lidar_cam[:3,:3]}\n{T_lidar_cam[:3,3]}")

    # === 2. 相机内参 ===
    fx = cam_cfg["cam_fx"]; fy = cam_cfg["cam_fy"]
    cx = cam_cfg["cam_cx"]; cy = cam_cfg["cam_cy"]
    d0, d1, d2, d3 = cam_cfg["cam_d0"], cam_cfg["cam_d1"], cam_cfg["cam_d2"], cam_cfg["cam_d3"]
    width  = cam_cfg["cam_width"]
    height = cam_cfg["cam_height"]
    # FAST-Calib 畸变顺序是 k1 k2 p1 p2
    k1, k2 = d0, d1
    p1, p2 = d2, d3
    print(f"Camera: {width}x{height} fx={fx} fy={fy} cx={cx} cy={cy}")
    print(f"Distortion (OPENCV): k1={k1} k2={k2} p1={p1} p2={p2}")

    # === 3. 读取轨迹 ===
    traj = []  # [(ts, T_world_lidar), ...]
    with open(args.trajectory) as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            res = tum_to_T(line)
            if res is not None:
                traj.append(res)
    print(f"Loaded trajectory: {len(traj)} poses")

    # === 4. 图像文件 → 时间戳 ===
    img_dir = Path(args.image_dir)
    img_files = sorted([p for p in img_dir.glob("*.png")])
    img_ts = {float(p.stem): p for p in img_files}
    print(f"Found {len(img_files)} PNG images")

    # === 5. 构造 COLMAP 输出 ===
    out = Path(args.output)
    (out / "images").mkdir(parents=True, exist_ok=True)

    # cameras.txt: 单个相机 OPENCV 模型 (fx fy cx cy k1 k2 p1 p2 k3 k4)
    with open(out / "cameras.txt", "w") as f:
        f.write("# Camera list (COLMAP text format)\n")
        f.write("# CAMERA_ID, MODEL, WIDTH, HEIGHT, PARAMS[]\n")
        # OPENCV 模型: fx fy cx cy k1 k2 p1 p2 (精确 8 参数)
        f.write(f"1 OPENCV {width} {height} "
                f"{fx} {fy} {cx} {cy} {k1} {k2} {p1} {p2}\n")

    # images.txt: 每张图像一行 (加上 POINTS2D 空行)
    used_ids = []
    image_id = 0
    with open(out / "images.txt", "w") as f:
        f.write("# Image list (COLMAP text format)\n")
        f.write("# IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME\n")
        f.write("# POINTS2D[] as (X, Y, POINT3D_ID)\n")

        for idx, (ts, T_world_lidar) in enumerate(traj):
            if idx % args.stride != 0:
                continue
            if ts not in img_ts:
                # 有时轨迹时间戳和图像时间戳略有出入, 找最近的
                keys = list(img_ts.keys())
                nearest = min(keys, key=lambda k: abs(k - ts))
                if abs(nearest - ts) > 0.1:
                    continue  # 差超过 0.1 秒跳过
                img_path = img_ts[nearest]
            else:
                img_path = img_ts[ts]

            # world 系下 camera 的位姿
            T_world_cam = T_world_lidar @ T_lidar_cam
            # COLMAP 需要 camera→world 变换 (把 world 点转到 camera 系)
            T_cam_world = invert_T(T_world_cam)
            qw, qx, qy, qz, tx, ty, tz = T_to_colmap_qvec_tvec(T_cam_world)

            image_id += 1
            img_name = img_path.name  # 保留原始时间戳文件名
            f.write(f"{image_id} {qw:.9f} {qx:.9f} {qy:.9f} {qz:.9f} "
                    f"{tx:.9f} {ty:.9f} {tz:.9f} 1 {img_name}\n")
            f.write("\n")  # POINTS2D 空行

            # 软链图像
            link = out / "images" / img_name
            if not link.exists():
                link.symlink_to(img_path.resolve())

            used_ids.append(image_id)

    # points3D.txt (空, 后面用 LiDAR 点云填充)
    with open(out / "points3D.txt", "w") as f:
        f.write("# 3D point list (COLMAP text format)\n")
        f.write("# 留空, 由 LiDAR 点云或 COLMAP dense 填充\n")

    print(f"\nCOLMAP dataset written to: {out}")
    print(f"  images.txt: {len(used_ids)} images")
    print(f"  cameras.txt: 1 camera (OPENCV)")
    print(f"  points3D.txt: 待填充")

if __name__ == "__main__":
    main()
