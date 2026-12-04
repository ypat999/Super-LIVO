# checkerboard_calib — 棋盘格相机内参标定工具

纯 OpenCV 的独立 CMake 工具，不依赖 ROS。用于怀疑镜头畸变/内参标定有问题时，用棋盘格重新标定并与现有标定量化对比。

## 与本工程的适配

- 畸变模型 OpenCV radtan 4 系数 `[k1, k2, p1, p2]`，k3 固定 0 —— 与 `config/camera_intrinsic.yaml`、`solution_a_lightweight/*/config/visual_*.yaml` 的 `cam_d` 一致；`super_livo_common::loadCameraIntrinsic`（`common/super_livo_common/include/super_livo_common/calibration_source.hpp`）也只取前 4 项。
- 产出的 `camera_intrinsic.yaml` 为 OpenCV FileStorage 格式（`camera_matrix` + `dist_coeffs`(1x5, 末位 k3=0) + 平铺键 `fx/fy/cx/cy/k1/k2/p1/p2`），已验证可被 `loadCameraIntrinsic` 直接读取。
- 同时打印可粘贴回 `visual_*.yaml` 的 `cam_fx/cam_fy/cam_cx/cam_cy/cam_d` 片段。
- `--compare` 对同一批角点用旧标定逐视求解 PnP 后对比 RMS，量化"旧标定差多少、差在哪些视"（不指定时默认尝试 `config/camera_intrinsic.yaml`）。

## 构建

```bash
cmake -S tools/checkerboard_calib -B tools/checkerboard_calib/build -DCMAKE_BUILD_TYPE=Release
cmake --build tools/checkerboard_calib/build -j
```

依赖：OpenCV（core/calib3d/imgproc/imgcodecs，≥4.5）、CMake ≥3.16、C++17。

## 采集图像来源（任选）

1. 跑 `visual_a_app` 时打开 `pcd.image_save.img_save_en` / `interval_sec`，`<save_dir>/image` 下按秒抽帧的 PNG 直接可用；
2. ros2 bag 回放 + `ros2 run image_view image_saver` 等任意方式落盘；
3. 相机实时画面的任意截图工具。

支持 png/jpg/jpeg/bmp/tif/tiff，可传多个目录/文件。

## 采集要求（重要）

- **15~30 张有效视**；分辨率必须一致（不一致的图会被自动跳过）。
- **务必让棋盘出现在画面四角与边缘**——畸变只在这些区域才暴露，纯中央视标不出 k1/k2。
- **姿态多样**：含 ≥30° 的强倾斜视。姿态单一时平面标定板的 K↔D 规范自由度解不开，fx 可漂移约 2% 且 RMS 依然很好看（合成数据实证：弱姿态下 k2 从 -0.05 漂到 -0.69 而 RMS 仍 <0.4 px）。
- 板占画面 1/3~2/3；棋盘完整入画；不过曝、不反光、无运动模糊；标定期间对焦/光圈锁定，标完镜头不许再动。

## 使用

```bash
tools/checkerboard_calib/build/checkerboard_calib \
  --images <图像目录或文件>... \
  [--cols 9 --rows 6 --square 0.025] \
  [--out <输出目录>] \
  [--compare <旧 camera_intrinsic.yaml>] \
  [--no-debug]
```

`--cols/--rows` 是**内角点**数（9x6 对应 10x7 格），`--square` 为格子边长（米，标定前建议用卡尺实测打印尺寸）。

## 输出

| 产物 | 说明 |
|---|---|
| `<out>/camera_intrinsic.yaml` | 新内参，可直接填入 `calib.camera_intrinsic_yaml` 生效 |
| stdout 的 `cam_*` 片段 | 粘贴回 `visual_*.yaml` 内联配置 |
| `<out>/detected/` | 角点检测叠加图（检出失败的图不在其中，便于排查） |
| `<out>/undistort_preview.png` | 角点覆盖最好一张的 原图/去畸变 上下对比，目视检查直线是否变直 |

stdout 还包含：
- 新标定 K、D、总体 RMS 与逐视 RMS 统计；
- **疑似离群视列表**（逐视 RMS 显著高于中位数，多为运动模糊/角点误检）——剔除后**重跑一次**再定稿；
- `--compare` 时输出旧标定逐视/总体 RMS 对比、"旧标定明显更差的视"清单（差值 >0.3 px），以及旧标定分辨率与当前图像不符的显式告警。

## 结果体检口径

- 总 RMS < 0.5 px 可用；逐视中位/最大值一并看。
- fx/fy 应近似相等；cx/cy 允许偏离光轴中心（装配偏心），但偏离超过幅面 5% 要排查。
- k2 绝对值 >0.3 通常意味着采集姿态不足，不是真畸变。
- 旧/新对比的前提是分辨率一致，不一致的旧参数直接作废重标。

## 更换内参后的生效闭环

1. 内参大改后，FAST-Calib 标出的相机-雷达外参（Rcl/Pcl）是在旧内参下得到的，需重跑 FAST-Calib 或至少复验投影一致性（holefix RMSE）。
2. bag 回放验证：`gate.max_reprojection_rmse` 的实测分布应下降；彩色点云边缘无红蓝重影。

## 局限

- 管线（`loadCameraIntrinsic` + `initUndistortRectifyMap`）目前只支持 radtan 4 参数；若重标后边缘视 RMS 仍压不下去，需要 k3/fisheye 模型，须同时改 loader 与管线，先用 `undistort_preview.png` 确认是否真有必要。
- 仅标单目内参/畸变，不做相机-IMU/相机-雷达外参（外参走 third_party/FAST-Calib-ROS2）。
