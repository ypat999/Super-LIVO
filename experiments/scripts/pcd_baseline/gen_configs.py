#!/usr/bin/env python3
"""Generate per-bag configs for A / B / FL2 baseline runs (13 bags).

Outputs:
  experiments/scripts/pcd_baseline/configs/a/<bag>.yaml
  experiments/scripts/pcd_baseline/configs/b/<bag>.yaml
  experiments/scripts/pcd_baseline/configs/fl2/<bag>.yaml
  experiments/scripts/pcd_baseline/configs/fl2/<bag>_cam.yaml
  experiments/scripts/pcd_baseline/configs/manifest.json
"""
import copy
import json
import os
import sys

import yaml

ROOT = "/home/ywj/git/Super-LIVO"
CFG_DIR = os.path.join(ROOT, "experiments/scripts/pcd_baseline/configs")
PCD_ROOT = "/home/ywj/slam_data/pcd"

# A staged-sync wait timeout (ms, wall time) for bags whose image messages arrive
# after the scan message or are republished from compressed topics.
A_SYNC_WAIT_MS = {
    "car": 140.0,
    "banner4": 140.0,
    "4f_office": 140.0,
    "4f_broad": 140.0,
    "all_ros2": 140.0,
    "room": 140.0,
    "r3live_hku_campus_seq_03": 140.0,
    "rtk_construction_seq2": 140.0,
}

# ---------------- camera / extrinsic constants ----------------
D_BRIGHT = [-0.076160, 0.123001, -0.00113, 0.000251]
RCL_BRIGHT = [0.00610193, -0.999863, -0.0154172,
              -0.00615449, 0.0153796, -0.999863,
              0.999962, 0.00619598, -0.0060598]
PCL_BRIGHT = [0.0194384, 0.104689, -0.0251952]

RCL_NTU = [0.0218308, 0.99976, -0.00201407,
           -0.0131205, 0.00230088, 0.999911,
           0.999676, -0.0218025, 0.0131676]
PCL_NTU = [0.122993, 0.0398643, -0.0577101]
D_NTU = [-0.288105327549552, 0.074578284234601,
         0.0007784489598138802, -0.0002277853975035461]

# rtk authoritative L->C (from fl2_cfg/rtk_construction_lvi.yaml)
RCL_RTK = [0.00108687, 0.99999887, -0.00103715,
           -0.38365052, -0.00054080, -0.92347820,
           -0.92347772, 0.00140160, 0.38364949]
PCL_RTK = [-0.000974, -0.084395, -0.031208]
D_RTK = [-0.14707811196570506, 0.08102897302832712,
         -0.00039435857931765405, 0.0006560130981826822]

RCL_MOVE = [-0.013742, -0.999894, 0.004880,
            0.453009, -0.010577, -0.891443,
            0.891400, -0.010040, 0.453106]
PCL_MOVE = [-0.001403, -0.091819, -0.034896]
D_MOVE = [0.0497170867, -0.0483412629, -0.0001973212, -0.0001345057]
MOVE_1280 = dict(w=1280, h=1024, fx=711.6090667175, fy=711.3351759805,
                 cx=646.4386478695, cy=491.0211525744)
MOVE_640 = dict(w=640, h=512, fx=355.80453335875, fy=355.66758799025,
                cx=323.21932393475, cy=245.5105762872)

RCL_R3LIVE = [-0.00113207, -0.9999999, 0.000504622,
              -0.0158688, -0.000486594, -0.999874,
              0.999873, -0.00113994, -0.0158682]
PCL_R3LIVE = [0.047484152, -0.030418419, -0.050601329]
D_R3LIVE = [-0.1080, 0.1050, -1.2872e-04, 5.7923e-05]
R3_640 = dict(w=640, h=512, fx=431.71205, fy=431.70855,
              cx=320.3404, cy=259.1696)
R3_1280 = dict(w=1280, h=1024, fx=863.4241, fy=863.4171,
               cx=640.6808, cy=518.3392)

RCL_ROOM = [-0.01947422, 0.0024993, 0.999807236,
            -0.999337825, -0.030789816, -0.019388109,
            0.030735424, -0.999522756, 0.003097253]
PCL_ROOM = [0.060776872, 0.026349007, -0.069456793]
D_ROOM = [-0.030312, 0.032308, -0.0000744, -0.0003438]

CFG_A_DIR = os.path.join(ROOT, "solution_a_lightweight/super_livo_visual_a/config")
LIO_CFG = os.path.join(ROOT, "third_party/Super-LIO/src/super_lio/config")
EXP_CFG = os.path.join(ROOT, "experiments/config")
RTK_FL2_DIR = "/home/ywj/slam_data/livo_bag/rtk_slam/fl2_cfg"

B_TEMPLATE = os.path.join(ROOT, "solution_b/super_livo_visual_b/config/default.yaml")

BAGS = [
    dict(key="Bright_Screen_Wall", bag_dir="/home/ywj/slam_data/livo_bag/Bright_Screen_Wall",
         image="/left_camera/image", lidar="/livox/lidar", imu="/livox/imu", lidar_msg="livox",
         offset=0.1, w=1280, h=1024, fx=1293.56944, fy=1293.3155, cx=626.91359, cy=522.799224,
         d=D_BRIGHT, Rcl=RCL_BRIGHT, Pcl=PCL_BRIGHT,
         lio_base=os.path.join(ROOT, "config/retail_lio.yaml"),
         a_base=os.path.join(CFG_A_DIR, "visual_a_params.yaml"), a_kind="params",
         fl2_kind="bright", fl2_base=os.path.join(ROOT, "third_party/FAST-LIVO2-ROS2/config/avia_lvi.yaml"),
         fl2_interval=-1, fl2_undistort=False, gravity_align=True, degenerate=False,
         compressed=None, expect_dim=(1280, 1024)),
    dict(key="Retail_Street", bag_dir="/home/ywj/slam_data/livo_bag/Retail_Street",
         image="/left_camera/image", lidar="/livox/lidar", imu="/livox/imu", lidar_msg="livox",
         offset=0.1, w=640, h=512, fx=646.78472, fy=646.65775, cx=313.456795, cy=261.399612,
         d=D_BRIGHT, Rcl=RCL_BRIGHT, Pcl=PCL_BRIGHT,
         lio_base=os.path.join(ROOT, "config/retail_lio.yaml"),
         a_base=os.path.join(CFG_A_DIR, "visual_a_params.yaml"), a_kind="params",
         fl2_kind="retail", fl2_base=os.path.join(ROOT, "config/retail_fl2.yaml"),
         fl2_interval=-1, fl2_undistort=False, gravity_align=False, degenerate=False,
         compressed=None, expect_dim=(640, 512)),
    dict(key="car", bag_dir="/home/ywj/slam_data/livo_bag/car",
         image="/left_camera/image", lidar="/livox/lidar", imu="/livox/imu", lidar_msg="livox",
         offset=-206700707.016298, **MOVE_640,
         d=D_MOVE, Rcl=RCL_MOVE, Pcl=PCL_MOVE,
         lio_base=os.path.join(ROOT, "common/super_livo_common/config/lio_move.yaml"),
         a_base=os.path.join(CFG_A_DIR, "visual_a_move.yaml"), a_kind="move640",
         fl2_kind="move", fl2_base=os.path.join(ROOT, "config/move_fl2.yaml"),
         fl2_interval=-1, fl2_undistort=True, gravity_align=True, degenerate=False,
         compressed=None, expect_dim=(640, 512)),
    dict(key="ntu_eee_01", bag_dir="/home/ywj/slam_data/livo_bag/ntu_viral/bags2/eee_01",
         image="/left/image_raw", lidar="/os1_cloud_node1/points", imu="/imu/imu", lidar_msg="pc2",
         offset=0.0, w=752, h=480, fx=425.0258563372763, fy=426.7976260903337,
         cx=386.0151866550880, cy=241.9130336743440,
         d=D_NTU, Rcl=RCL_NTU, Pcl=PCL_NTU,
         lio_base=os.path.join(LIO_CFG, "NTU.yaml"),
         a_base=os.path.join(CFG_A_DIR, "visual_a_ntu.yaml"), a_kind="ntu",
         fl2_kind="ntu", fl2_base=os.path.join(ROOT, "third_party/FAST-LIVO2-ROS2/config/NTU_VIRAL.yaml"),
         fl2_interval=-1, fl2_undistort=False, gravity_align=False, degenerate=True,
         compressed=None, expect_dim=(752, 480)),
    dict(key="ntu_eee_03", bag_dir="/home/ywj/slam_data/livo_bag/ntu_viral/bags2/eee_03",
         image="/left/image_raw", lidar="/os1_cloud_node1/points", imu="/imu/imu", lidar_msg="pc2",
         offset=0.0, w=752, h=480, fx=425.0258563372763, fy=426.7976260903337,
         cx=386.0151866550880, cy=241.9130336743440,
         d=D_NTU, Rcl=RCL_NTU, Pcl=PCL_NTU,
         lio_base=os.path.join(LIO_CFG, "NTU.yaml"),
         a_base=os.path.join(CFG_A_DIR, "visual_a_ntu.yaml"), a_kind="ntu",
         fl2_kind="ntu", fl2_base=os.path.join(ROOT, "third_party/FAST-LIVO2-ROS2/config/NTU_VIRAL.yaml"),
         fl2_interval=-1, fl2_undistort=False, gravity_align=False, degenerate=True,
         compressed=None, expect_dim=(752, 480)),
    dict(key="rtk_construction_seq2", bag_dir="/home/ywj/slam_data/livo_bag/rtk_slam/construction_seq2",
         image="/camera/image_raw", lidar="/livox/lidar", imu="/livox/imu", lidar_msg="livox",
         offset=0.0, w=1600, h=1200, fx=890.6048325304455, fy=890.6189647772335,
         cx=780.9722805357044, cy=589.7898852172461,
         d=D_RTK, Rcl=RCL_RTK, Pcl=PCL_RTK,
         lio_base=os.path.join(EXP_CFG, "livox_360_visa_off.yaml"),
         a_base=os.path.join(CFG_A_DIR, "visual_a_rtk.yaml"), a_kind="rtk",
         fl2_kind="rtk", fl2_base=os.path.join(RTK_FL2_DIR, "rtk_construction_lvi.yaml"),
         fl2_interval=50, fl2_undistort=True, gravity_align=True, degenerate=False,
         compressed="/camera/image_raw/compressed", expect_dim=(1600, 1200)),
    dict(key="r3live_degenerate_seq_00", bag_dir="/home/ywj/slam_data/livo_bag/r3live_degenerate_seq_00",
         image="/camera/image_color", lidar="/livox/lidar", imu="/livox/imu", lidar_msg="livox",
         offset=0.0, **R3_640,
         d=D_R3LIVE, Rcl=RCL_R3LIVE, Pcl=PCL_R3LIVE,
         lio_base=os.path.join(LIO_CFG, "r3live.yaml"),
         a_base=os.path.join(CFG_A_DIR, "visual_a_params.yaml"), a_kind="r3live",
         fl2_kind="r3live", fl2_base=os.path.join(ROOT, "config/bright_fl2.yaml"),
         fl2_interval=-1, fl2_undistort=True, gravity_align=False, degenerate=False,
         compressed=None, expect_dim=(640, 512)),
    dict(key="r3live_hku_campus_seq_03", bag_dir="/home/ywj/slam_data/livo_bag/r3live_hku_campus_seq_03",
         image="/camera/image_color", lidar="/livox/lidar", imu="/livox/imu", lidar_msg="livox",
         offset=0.0, **R3_1280,
         d=D_R3LIVE, Rcl=RCL_R3LIVE, Pcl=PCL_R3LIVE,
         lio_base=os.path.join(LIO_CFG, "r3live.yaml"),
         a_base=os.path.join(CFG_A_DIR, "visual_a_params.yaml"), a_kind="r3live",
         fl2_kind="r3live", fl2_base=os.path.join(ROOT, "config/bright_fl2.yaml"),
         fl2_interval=-1, fl2_undistort=True, gravity_align=False, degenerate=False,
         compressed="/camera/image_color/compressed", expect_dim=(1280, 1024)),
    dict(key="banner4", bag_dir="/home/ywj/slam_data/livo_bag/banner4",
         image="/left_camera/image", lidar="/livox/lidar", imu="/livox/imu", lidar_msg="livox",
         offset=-205899321.3040, **MOVE_1280,
         d=D_MOVE, Rcl=RCL_MOVE, Pcl=PCL_MOVE,
         lio_base=os.path.join(ROOT, "common/super_livo_common/config/lio_move.yaml"),
         a_base=os.path.join(CFG_A_DIR, "visual_a_move.yaml"), a_kind="move1280",
         fl2_kind="move", fl2_base=os.path.join(ROOT, "config/move_fl2.yaml"),
         fl2_interval=-1, fl2_undistort=True, gravity_align=True, degenerate=False,
         compressed=None, expect_dim=(1280, 1024)),
    dict(key="4f_office", bag_dir="/home/ywj/slam_data/livo_bag/4f_office",
         image="/left_camera/image", lidar="/livox/lidar", imu="/livox/imu", lidar_msg="livox",
         offset=-206597948.056173, **MOVE_640,
         d=D_MOVE, Rcl=RCL_MOVE, Pcl=PCL_MOVE,
         lio_base=os.path.join(ROOT, "common/super_livo_common/config/lio_move.yaml"),
         a_base=os.path.join(CFG_A_DIR, "visual_a_move.yaml"), a_kind="move640",
         fl2_kind="move", fl2_base=os.path.join(ROOT, "config/move_fl2.yaml"),
         fl2_interval=-1, fl2_undistort=True, gravity_align=True, degenerate=False,
         compressed=None, expect_dim=(640, 512)),
    dict(key="4f_broad", bag_dir="/home/ywj/slam_data/livo_bag/4f_broad",
         image="/left_camera/image", lidar="/livox/lidar", imu="/livox/imu", lidar_msg="livox",
         offset=-206613087.033328, **MOVE_640,
         d=D_MOVE, Rcl=RCL_MOVE, Pcl=PCL_MOVE,
         lio_base=os.path.join(ROOT, "common/super_livo_common/config/lio_move.yaml"),
         a_base=os.path.join(CFG_A_DIR, "visual_a_move.yaml"), a_kind="move640",
         fl2_kind="move", fl2_base=os.path.join(ROOT, "config/move_fl2.yaml"),
         fl2_interval=-1, fl2_undistort=True, gravity_align=True, degenerate=False,
         compressed=None, expect_dim=(640, 512)),
    dict(key="all_ros2", bag_dir="/home/ywj/slam_data/livo_bag/all_ros2",
         image="/left_camera/image", lidar="/livox/lidar", imu="/livox/imu", lidar_msg="livox",
         offset=-204262819.036100, **MOVE_1280,
         d=D_MOVE, Rcl=RCL_MOVE, Pcl=PCL_MOVE,
         lio_base=os.path.join(ROOT, "common/super_livo_common/config/lio_move.yaml"),
         a_base=os.path.join(CFG_A_DIR, "visual_a_move.yaml"), a_kind="move1280",
         fl2_kind="move", fl2_base=os.path.join(ROOT, "config/move_fl2.yaml"),
         fl2_interval=-1, fl2_undistort=True, gravity_align=True, degenerate=False,
         compressed=None, expect_dim=(1280, 1024)),
    dict(key="room", bag_dir="/home/ywj/slam_data/livo_bag/rosbag2_fastlivo2_2026_10_30-18_00_25",
         image="/camera/color/image_raw", lidar="/livox/lidar", imu="/livox/imu", lidar_msg="pc2",
         offset=0.09984, w=1280, h=800, fx=611.5093994140625, fy=611.7654418945312,
         cx=639.8602905273438, cy=397.16888427734375,
         d=D_ROOM, Rcl=RCL_ROOM, Pcl=PCL_ROOM,
         lio_base=os.path.join(EXP_CFG, "livox_360_visa_room_off.yaml"),
         a_base=os.path.join(CFG_A_DIR, "visual_a_room.yaml"), a_kind="room",
         fl2_kind="room", fl2_base=os.path.join(ROOT, "config/move_fl2.yaml"),
         fl2_interval=-1, fl2_undistort=True, gravity_align=True, degenerate=False,
         compressed=None, expect_dim=(1280, 800)),
]


def load_yaml(path):
    with open(path, "r") as f:
        return yaml.safe_load(f)


def save_yaml(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False, default_flow_style=False, width=200)
    # validate round-trip
    with open(path, "r") as f:
        yaml.safe_load(f)


def get_params(data):
    """Return the ros__parameters dict from either '/**' or a named root."""
    for root in ("/**", "laserMapping", "super_lio"):
        if root in data:
            return data[root]["ros__parameters"]
    raise RuntimeError("no recognized root: %s" % list(data.keys()))


def set_ros_param(cur, dotted, value):
    """Set ROS param name (dot separated) inside a params dict; supports nested dicts
    and pre-existing flat dotted keys."""
    if dotted in cur:
        cur[dotted] = value
        return
    if "." not in dotted:
        cur[dotted] = value
        return
    head, rest = dotted.split(".", 1)
    if head in cur:
        if isinstance(cur[head], dict):
            set_ros_param(cur[head], rest, value)
            return
        # scalar leaf already exists at this prefix (e.g. "inject: true");
        # keep it and store the dotted child as a flat key next to it.
        cur[dotted] = value
        return
    cur[head] = {}
    set_ros_param(cur[head], rest, value)


# ---------------- A ----------------
A_TEMPLATE = os.path.join(
    ROOT, "solution_a_lightweight/super_livo_visual_a/config/default.yaml")
A_LIO_BASE = os.path.join(ROOT, "config/retail_lio.yaml")


def make_a(bag):
    # default.yaml 是方案 A 的默认基线配置（合并视觉参数 + A canonical LIO 覆盖）。
    # 视觉段全部取自 default.yaml，仅按 bag 覆盖相机/话题/外参和基准输出路径；
    # LIO 主干由 run_bag.sh 先传入的 per-bag LIO_BASE 提供，这里只叠加
    # default.yaml 相对 retail_lio 的 A canonical LIO 覆盖（含 dense 输出开关）。
    key = bag["key"]
    defaults = get_params(load_yaml(A_TEMPLATE))
    retail = get_params(load_yaml(A_LIO_BASE))
    params = {}

    # A canonical LIO 覆盖（delta/deskew/huber/init/trust 等），必须对所有 bag 生效
    for k, v in defaults.items():
        if not k.startswith("lio."):
            continue
        if retail.get(k, "<MISSING>") != v:
            params[k] = v
    # 彩色点云依赖的 dense body 输出与关闭 LIO 地图落盘
    params["lio.output.map"] = True
    params["lio.output.map_body"] = True
    params["lio.output.dense"] = True
    params["lio.output.dense_body"] = True
    params["lio.output.pub_step"] = 1
    params["lio.map.save_map"] = False
    params["split.rgb_voxel_size"] = 0.0

    # 视觉段：default.yaml 的全部 super_livo_visual.* 参数
    params.update({k: v for k, v in defaults.items()
                   if k.startswith("super_livo_visual.")})
    nsv = "super_livo_visual."
    work_a = "%s/%s/a" % (PCD_ROOT, key)

    def setp(suffix, value):
        params[nsv + suffix] = value

    # bag 相机 / 话题 / 外参覆盖
    setp("image_topic", bag["image"])
    setp("img_time_offset", bag["offset"])
    setp("scale", 1.0)
    setp("cam_width", bag["w"])
    setp("cam_height", bag["h"])
    setp("cam_fx", bag["fx"])
    setp("cam_fy", bag["fy"])
    setp("cam_cx", bag["cx"])
    setp("cam_cy", bag["cy"])
    setp("cam_d", list(bag["d"]))
    setp("Rcl", list(bag["Rcl"]))
    setp("Pcl", list(bag["Pcl"]))

    # 基准运行所需的输出 / 调试 / 标定路径（不改算法开关）
    setp("image.max_age_sec", 0.0)
    setp("image.shm_enable", False)
    setp("clock_calib_en", False)
    setp("image_save.img_save_en", False)
    setp("visual.decimate", 1)
    # 标定文件覆盖会盖掉 per-bag 内参/外参，统一清空
    setp("calib.camera_intrinsic_yaml", "")
    setp("calib.fast_calib_result", "")
    params.pop(nsv + "fast_calib_result", None)

    # 彩色 PCD：单体素不降采样 / 不去重 / 不输出无色点和 highlight；退出时落盘
    setp("pcd.save_dir", work_a)
    setp("pcd.save_interval_sec", 0.0)
    setp("pcd.save_interval_frames", 0)
    setp("pcd.save_frame", False)
    setp("pcd.shard_interval_sec", 0.0)
    setp("pcd.save_uncolored", False)
    setp("pcd.save_highlight", False)
    setp("pcd.merge_highlight_into_colored", False)
    setp("pcd.save_source_sweep_index", False)
    setp("pcd.max_points", 0)
    setp("pcd.median_voxel_size", 0.0)
    setp("pcd.median_outlier_distance", 0.0)
    setp("pcd.map_dedup_voxel", 0.0)
    setp("pcd.nn_color_transfer", False)
    setp("pcd.adaptive_color_fusion", False)
    setp("pcd.voxel_outlier_filter", False)
    setp("pcd.online_map_reproject_max_points", 0)

    # 轨迹/调试输出路径
    setp("color.enable_output", True)
    setp("evo.pose_output_en", True)
    setp("evo.save_dir", work_a)
    setp("evo.seq_name", "eskf_inject")
    setp("evo.interval", 1)
    setp("debug.enable", True)
    setp("debug.visual", True)
    setp("debug.pose", True)
    setp("debug.pose_trace_csv", work_a + "/pose_trace.csv")
    setp("voxel_patch.trace_csv", work_a + "/voxel_patch_trace.csv")
    setp("runtime.mode", "visual-debug")
    setp("update.enable", True)
    setp("inject.trace_csv", work_a + "/injection_trace.csv")
    if key == "Retail_Street":
        # run_four_products.sh: non-bright (640x512 retail) disables overexposed filter
        setp("color.overexposed_min", 0)

    out = {"/**": {"ros__parameters": params}}
    path = os.path.join(CFG_DIR, "a", key + ".yaml")
    save_yaml(path, out)
    return path


# ---------------- B ----------------
def make_b(bag):
    # default.yaml 是方案 B 的默认配置；只继承其中的 visual_lite.* 视觉参数，
    # LIO 主干由 run_bag.sh 先传入的 per-bag LIO_BASE 提供，相机/话题/外参按 bag 覆盖。
    data = load_yaml(B_TEMPLATE)
    params = {k: v for k, v in get_params(data).items()
              if k.startswith("visual_lite.")}
    key = bag["key"]

    params["cam_model"] = "Pinhole"
    params["cam_width"] = bag["w"]
    params["cam_height"] = bag["h"]
    params["cam_scale"] = 1.0
    params["cam_fx"] = bag["fx"]
    params["cam_fy"] = bag["fy"]
    params["cam_cx"] = bag["cx"]
    params["cam_cy"] = bag["cy"]
    for i in range(4):
        params["cam_d%d" % i] = bag["d"][i]

    params["visual_lite.mode"] = "enabled"
    params["visual_lite.image_topic"] = bag["image"]
    params["visual_lite.img_time_offset"] = bag["offset"]
    params["visual_lite.fx"] = bag["fx"]
    params["visual_lite.fy"] = bag["fy"]
    params["visual_lite.cx"] = bag["cx"]
    params["visual_lite.cy"] = bag["cy"]
    params["visual_lite.width"] = bag["w"]
    params["visual_lite.height"] = bag["h"]
    params["visual_lite.Rcl"] = list(bag["Rcl"])
    params["visual_lite.Pcl"] = list(bag["Pcl"])
    params["visual_lite.output_dir"] = "%s/%s/b" % (PCD_ROOT, key)
    # B offline feed matches topic names by exact string; some LIO base configs
    # omit the leading '/', so pin the bag's actual topics here.
    set_ros_param(params, "lio.ros.lidar_topic", bag["lidar"])
    set_ros_param(params, "lio.ros.imu_topic", bag["imu"])
    # Match 2026-12-23 baseline: photometric on, deterministic offline bag feed
    # for bags that carry raw Image topics (compressed-only bags stay online).
    params["visual_lite.photometric_enabled"] = True
    b_offline = bag["compressed"] is None
    if b_offline:
        params["visual_lite.offline_bag"] = bag["bag_dir"]
        params["visual_lite.offline_lidar_type"] = (
            "pointcloud2" if bag["lidar_msg"] == "pc2" else "livox_custom")
        params["visual_lite.offline_duration_s"] = 0.0
        params["visual_lite.offline_drain_each_lidar"] = True
    else:
        params["visual_lite.offline_bag"] = ""
    params["visual_lite.dump_photometric_samples"] = False
    params["visual_lite.dump_voxel_pose_refinement"] = False
    params["visual_lite.record_body_xyz"] = False
    # colored-only output guarantees
    params["visual_lite.color_fill_uncolored"] = False
    params["visual_lite.color_texel_consensus"] = False
    params["visual_lite.color_multi_view"] = False

    out = {"/**": {"ros__parameters": params}}
    path = os.path.join(CFG_DIR, "b", key + ".yaml")
    save_yaml(path, out)
    return path


# ---------------- FL2 ----------------
def make_fl2(bag):
    data = load_yaml(bag["fl2_base"])
    params = get_params(data)
    key = bag["key"]
    kind = bag["fl2_kind"]

    set_ros_param(params, "common.img_topic", bag["image"])
    set_ros_param(params, "common.lid_topic", bag["lidar"])
    set_ros_param(params, "common.imu_topic", bag["imu"])
    set_ros_param(params, "common.img_en", 1)
    set_ros_param(params, "common.lidar_en", 1)
    if kind == "room":
        set_ros_param(params, "common.livox_msg_type", "pointcloud2")
    elif bag["lidar_msg"] == "livox":
        # bag 的雷达消息是 livox_ros_driver2/CustomMsg；官方 avia_lvi.yaml 默认写的是
        # livox_interfaces，需按 bag 实际消息类型覆盖，否则收不到点云
        set_ros_param(params, "common.livox_msg_type", "livox_ros_driver2")
    set_ros_param(params, "time_offset.img_time_offset", bag["offset"])
    set_ros_param(params, "time_offset.imu_time_offset", 0.0)

    if kind in ("r3live", "room"):
        set_ros_param(params, "extrin_calib.Rcl", list(bag["Rcl"]))
        set_ros_param(params, "extrin_calib.Pcl", list(bag["Pcl"]))
    if kind == "r3live":
        set_ros_param(params, "lio.voxel_size", 0.5)
        set_ros_param(params, "lio.max_layer", 2)
        set_ros_param(params, "lio.max_points_num", 50)

    set_ros_param(params, "camera.undistort_en", bool(bag["fl2_undistort"]))
    set_ros_param(params, "camera.dist_coeffs", list(bag["d"]))

    if kind != "bright":
        # Bright 直接使用官方 avia_lvi.yaml 的 rolling_shutter / uav 默认值
        set_ros_param(params, "rolling_shutter.enable", False)
        set_ros_param(params, "rolling_shutter.td_estimate_enable", False)
        set_ros_param(params, "uav.gravity_align_en", bool(bag["gravity_align"]))

    set_ros_param(params, "evo.seq_name", key)
    set_ros_param(params, "evo.pose_output_en", False)

    # fl2 彩点云默认配置（2026-12-30 定版）：不裁剪视觉地图窗口（交由 fork vio_pv_accum_ 累积），
    # VIO 位姿着色、仅保留着色点、PCD 不做体素降采样。改这里即可保证重生成 yaml 不丢默认值。
    set_ros_param(params, "vio.visual_map_window_sec", 0.0)
    set_ros_param(params, "publish.color_on_vio", True)
    set_ros_param(params, "publish.keep_uncolored_points", False)
    set_ros_param(params, "publish.dense_map_en", True)

    set_ros_param(params, "pcd_save.pcd_save_en", True)
    set_ros_param(params, "pcd_save.filter_size_pcd", 0.0)
    set_ros_param(params, "pcd_save.interval", int(bag["fl2_interval"]))
    set_ros_param(params, "pcd_save.type", 0)
    set_ros_param(params, "pcd_save.colmap_output_en", False)

    set_ros_param(params, "image_save.img_save_en", False)

    out = {"/**": {"ros__parameters": params}}
    path = os.path.join(CFG_DIR, "fl2", key + ".yaml")
    save_yaml(path, out)

    cam = {
        "/**": {
            "ros__parameters": {
                "cam_model": "Pinhole",
                "cam_width": bag["w"],
                "cam_height": bag["h"],
                "scale": 1.0,
                "cam_fx": bag["fx"],
                "cam_fy": bag["fy"],
                "cam_cx": bag["cx"],
                "cam_cy": bag["cy"],
                "cam_d0": bag["d"][0],
                "cam_d1": bag["d"][1],
                "cam_d2": bag["d"][2],
                "cam_d3": bag["d"][3],
            }
        }
    }
    cam_path = os.path.join(CFG_DIR, "fl2", key + "_cam.yaml")
    save_yaml(cam_path, cam)
    return path, cam_path


def flat_params(path):
    """Flatten yaml ros__parameters into dotted-name -> value for validation."""
    data = load_yaml(path)
    params = get_params(data)
    out = {}

    def walk(prefix, d):
        for k, v in d.items():
            name = "%s.%s" % (prefix, k) if prefix else k
            if isinstance(v, dict):
                walk(name, v)
            else:
                out[name] = v
    walk("", params)
    return out


def main():
    manifest = []
    for bag in BAGS:
        a_path = make_a(bag)
        b_path = make_b(bag)
        fl2_path, cam_path = make_fl2(bag)
        manifest.append(dict(
            key=bag["key"], bag_dir=bag["bag_dir"],
            image_topic=bag["image"], lidar_topic=bag["lidar"], imu_topic=bag["imu"],
            lidar_msg=bag["lidar_msg"], compressed_topic=bag["compressed"],
            expect_w=bag["w"], expect_h=bag["h"],
            lio_base=bag["lio_base"], a_cfg=a_path, b_cfg=b_path,
            fl2_cfg=fl2_path, fl2_cam_cfg=cam_path,
            fl2_interval=bag["fl2_interval"], degenerate=bag["degenerate"],
            b_offline=(bag["compressed"] is None),
        ))

        # ---- validation print ----
        fa = flat_params(a_path)
        fb = flat_params(b_path)
        ff = flat_params(fl2_path)
        fc = flat_params(cam_path)
        checks = []
        def chk(name, cond, val):
            checks.append((name, bool(cond), val))

        chk("A pcd.median_voxel_size==0", fa.get("super_livo_visual.pcd.median_voxel_size") == 0.0, fa.get("super_livo_visual.pcd.median_voxel_size"))
        chk("A save_uncolored False", fa.get("super_livo_visual.pcd.save_uncolored") is False, fa.get("super_livo_visual.pcd.save_uncolored"))
        chk("A save_highlight False", fa.get("super_livo_visual.pcd.save_highlight") is False, fa.get("super_livo_visual.pcd.save_highlight"))
        chk("A save_dir", fa.get("super_livo_visual.pcd.save_dir") == "%s/%s/a" % (PCD_ROOT, bag["key"]), fa.get("super_livo_visual.pcd.save_dir"))
        chk("A offset", fa.get("super_livo_visual.img_time_offset") == bag["offset"], fa.get("super_livo_visual.img_time_offset"))
        chk("A topic", fa.get("super_livo_visual.image_topic") == bag["image"], fa.get("super_livo_visual.image_topic"))
        chk("A width", fa.get("super_livo_visual.cam_width") == bag["w"], fa.get("super_livo_visual.cam_width"))
        chk("A calib cleared", fa.get("super_livo_visual.calib.camera_intrinsic_yaml", "") == "" and fa.get("super_livo_visual.calib.fast_calib_result", "") == "", (fa.get("super_livo_visual.calib.camera_intrinsic_yaml"), fa.get("super_livo_visual.calib.fast_calib_result")))
        chk("A max_age 0", fa.get("super_livo_visual.image.max_age_sec") == 0.0, fa.get("super_livo_visual.image.max_age_sec"))
        chk("A clock_calib False", fa.get("super_livo_visual.clock_calib_en") is False, fa.get("super_livo_visual.clock_calib_en"))
        chk("A inject staged canonical",
            fa.get("super_livo_visual.inject.require_navigation_apply") is False
            and fa.get("super_livo_visual.inject.require_lidar_degraded") is False
            and fa.get("super_livo_visual.inject.require_holdout") is True
            and fa.get("super_livo_visual.inject.independent_holdout") is True
            and fa.get("super_livo_visual.inject.require_eskf_converged") is False,
            (fa.get("super_livo_visual.inject.require_navigation_apply"),
             fa.get("super_livo_visual.inject.require_lidar_degraded"),
             fa.get("super_livo_visual.inject.independent_holdout"),
             fa.get("super_livo_visual.inject.require_eskf_converged")))
        exp_wait = A_SYNC_WAIT_MS.get(bag["key"], 40.0)
        chk("A inject sync_wait", fa.get("super_livo_visual.inject.sync_wait_timeout_ms") == exp_wait, fa.get("super_livo_visual.inject.sync_wait_timeout_ms"))
        chk("A inject trace_csv", fa.get("super_livo_visual.inject.trace_csv") == "%s/%s/a/injection_trace.csv" % (PCD_ROOT, bag["key"]), fa.get("super_livo_visual.inject.trace_csv"))
        chk("B lio topics", fb.get("lio.ros.lidar_topic") == bag["lidar"] and fb.get("lio.ros.imu_topic") == bag["imu"], (fb.get("lio.ros.lidar_topic"), fb.get("lio.ros.imu_topic")))
        chk("A trust guards off",
            fa.get("lio.observe.trust_guard_en") is False and fa.get("lio.observe.frame_gap_guard_en") is False,
            (fa.get("lio.observe.trust_guard_en"), fa.get("lio.observe.frame_gap_guard_en")))
        chk("A split.rgb_voxel_size 0", fa.get("split.rgb_voxel_size") == 0.0, fa.get("split.rgb_voxel_size"))
        chk("B dump_photo False", fb.get("visual_lite.dump_photometric_samples") is False, fb.get("visual_lite.dump_photometric_samples"))
        chk("B photometric True", fb.get("visual_lite.photometric_enabled") is True, fb.get("visual_lite.photometric_enabled"))
        chk("B offline_bag", fb.get("visual_lite.offline_bag") == (bag["bag_dir"] if bag["compressed"] is None else ""), fb.get("visual_lite.offline_bag"))
        chk("B output_dir", fb.get("visual_lite.output_dir") == "%s/%s/b" % (PCD_ROOT, bag["key"]), fb.get("visual_lite.output_dir"))
        chk("B topic", fb.get("visual_lite.image_topic") == bag["image"], fb.get("visual_lite.image_topic"))
        chk("B offset", fb.get("visual_lite.img_time_offset") == bag["offset"], fb.get("visual_lite.img_time_offset"))
        chk("B width", fb.get("cam_width") == bag["w"], fb.get("cam_width"))
        chk("FL2 img_topic", ff.get("common.img_topic") == bag["image"], ff.get("common.img_topic"))
        chk("FL2 offset", ff.get("time_offset.img_time_offset") == bag["offset"], ff.get("time_offset.img_time_offset"))
        chk("FL2 pcd_save_en True", ff.get("pcd_save.pcd_save_en") is True, ff.get("pcd_save.pcd_save_en"))
        chk("FL2 filter 0.0", ff.get("pcd_save.filter_size_pcd") == 0.0, ff.get("pcd_save.filter_size_pcd"))
        chk("FL2 keep_uncolored False", ff.get("publish.keep_uncolored_points") is False, ff.get("publish.keep_uncolored_points"))
        chk("FL2 color_on_vio True", ff.get("publish.color_on_vio") is True, ff.get("publish.color_on_vio"))
        chk("FL2 vmw 0.0", ff.get("vio.visual_map_window_sec") == 0.0, ff.get("vio.visual_map_window_sec"))
        chk("FL2 img_en 1", ff.get("common.img_en") == 1, ff.get("common.img_en"))
        chk("FL2 interval", ff.get("pcd_save.interval") == bag["fl2_interval"], ff.get("pcd_save.interval"))
        chk("FL2 undistort", ff.get("camera.undistort_en") == bag["fl2_undistort"], ff.get("camera.undistort_en"))
        chk("FL2 gravity_align", ff.get("uav.gravity_align_en") == bag["gravity_align"], ff.get("uav.gravity_align_en"))
        chk("FL2 cam width", fc.get("cam_width") == bag["w"], fc.get("cam_width"))
        chk("FL2 cam fx", abs(fc.get("cam_fx") - bag["fx"]) < 1e-6, fc.get("cam_fx"))
        chk("FL2 lidar_type", ff.get("preprocess.lidar_type") == (8 if bag["lidar_msg"] == "pc2" and bag["key"] != "ntu_eee_01" and bag["key"] != "ntu_eee_03" else (3 if bag["lidar_msg"] == "pc2" else (1 if bag["fl2_kind"] in ("bright", "retail", "r3live") else 8))), ff.get("preprocess.lidar_type"))

        bad = [c for c in checks if not c[1]]
        status = "OK " if not bad else "BAD"
        print("[%s] %s  (A/B/FL2 configs written)" % (status, bag["key"]))
        for name, ok, val in bad:
            print("      FAIL %s -> %r" % (name, val))
        if bad:
            return 1

    manifest_path = os.path.join(CFG_DIR, "manifest.json")
    with open(manifest_path, "w") as f:
        json.dump(manifest, f, indent=2)
    print("manifest:", manifest_path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
