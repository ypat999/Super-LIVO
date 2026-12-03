// ============================================================================
// 棋盘格相机内参标定工具（third_party 独立工具，只依赖 OpenCV，不依赖 ROS）。
// ----------------------------------------------------------------------------
// 目的：怀疑现有镜头畸变标定有问题时，用棋盘格重新标内参并量化对比。
// 输出与当前组件严格适配：
//   - 畸变模型 OpenCV radtan，4 系数 [k1, k2, p1, p2]，k3 固定 0（与
//     config/camera_intrinsic.yaml、visual_a_*.yaml 的 cam_d 一致；
//     super_livo_common::loadCameraIntrinsic 也只取 4 项）；
//   - 产出 camera_intrinsic.yaml（OpenCV FileStorage 格式，含平铺键
//     fx/fy/cx/cy/k1/k2/p1/p2），可直接被 visual_a_app / visual_b_app 读取；
//   - 同时打印 visual_a_*.yaml 里 cam_d 的粘贴片段；
//   - 可选 --compare 对同一批图用旧标定逐视重投影，量化"旧标定差多少"。
//
// 采集图像来源（任选）：
//   1. 跑 visual_a_app 时把 pcd.image_save.img_save_en/interval_sec 打开，
//      <save_dir>/image 下按秒抽帧的 PNG 直接可用；
//   2. ros2 bag 回放 + `ros2 run image_view image_saver` 等任意方式落盘；
//   3. 相机实时时用任何截图工具。
// 采集要求：15~30 张；棋盘在不同距离/角度/画面位置（务必覆盖四角与边缘，
// 畸变只在这些区域才暴露）；棋盘完整入画、不过曝、不运动模糊。
// ============================================================================
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/core/utils/filesystem.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace {

// ---------------------------------------------------------------------------
// 参数与帮助
// ---------------------------------------------------------------------------
struct Options {
  std::vector<std::string> image_paths;  // 文件或目录，目录做一层展开
  int cols = 9;                          // 棋盘内角点列数
  int rows = 6;                          // 棋盘内角点行数
  double square = 0.025;                 // 格子边长（米）
  std::string out_dir = "checkerboard_calib_out";
  std::string compare_yaml;              // 旧 camera_intrinsic.yaml（可选）
  bool save_debug = true;                // 落盘角点检测图与去畸变预览
};

void printHelp(const char* argv0) {
  std::cout
      << "棋盘格相机内参标定工具（radtan 4 系数，适配 Super-LIVO camera_intrinsic.yaml）\n"
      << "\n用法: " << argv0 << " --images <目录或文件>... [选项]\n"
      << "\n选项:\n"
      << "  --images PATH...   含棋盘格照片的目录/文件（可多个，必填）\n"
      << "                     支持 png/jpg/jpeg/bmp/tif/tiff\n"
      << "  --cols N           棋盘内角点列数（默认 9，即 10 格）\n"
      << "  --rows N           棋盘内角点行数（默认 6，即 7 格）\n"
      << "  --square M         格子边长（米，默认 0.025）\n"
      << "  --out DIR          输出目录（默认 checkerboard_calib_out）\n"
      << "  --compare YAML     旧标定 camera_intrinsic.yaml，逐视对比 RMS\n"
      << "                     （默认对比 /home/ywj/git/Super-LIVO/config/camera_intrinsic.yaml，"
         "若存在）\n"
      << "  --no-debug         不写角点检测图/去畸变预览\n"
      << "  -h, --help         本帮助\n"
      << "\n输出（--out 目录下）:\n"
      << "  camera_intrinsic.yaml   可直接填入 calib.camera_intrinsic_yaml\n"
      << "  cam_d 片段（stdout）    粘回 visual_a_*.yaml / visual_b_*.yaml\n"
      << "  detected/               角点检测叠加图（检测失败的不在其中）\n"
      << "  undistort_preview.png   原图 vs 去畸变 并排预览（看直线是否直）\n"
      << "\n采集建议: 15~30 张，多距离多角度，务必让棋盘出现在画面四角和边缘。\n";
}

bool parseArgs(int argc, char** argv, Options& opt) {
  std::vector<std::string> args(argv + 1, argv + argc);
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string& a = args[i];
    auto need_value = [&](const char* name, std::string& dst) -> bool {
      if (i + 1 >= args.size()) {
        std::cerr << "错误: " << name << " 缺少参数值\n";
        return false;
      }
      dst = args[++i];
      return true;
    };
    if (a == "-h" || a == "--help") {
      printHelp(argv[0]);
      return false;
    } else if (a == "--images") {
      // 后续所有非 -- 开头的 token 都算图像路径，方便一次传多个目录。
      while (i + 1 < args.size() && args[i + 1].rfind("--", 0) != 0) {
        opt.image_paths.push_back(args[++i]);
      }
      if (opt.image_paths.empty()) {
        std::cerr << "错误: --images 后至少要有一个目录或文件\n";
        return false;
      }
    } else if (a == "--cols") {
      std::string v;
      if (!need_value("--cols", v)) return false;
      opt.cols = std::atoi(v.c_str());
    } else if (a == "--rows") {
      std::string v;
      if (!need_value("--rows", v)) return false;
      opt.rows = std::atoi(v.c_str());
    } else if (a == "--square") {
      std::string v;
      if (!need_value("--square", v)) return false;
      opt.square = std::atof(v.c_str());
    } else if (a == "--out") {
      if (!need_value("--out", opt.out_dir)) return false;
    } else if (a == "--compare") {
      if (!need_value("--compare", opt.compare_yaml)) return false;
    } else if (a == "--no-debug") {
      opt.save_debug = false;
    } else {
      std::cerr << "错误: 未知参数 " << a << "\n";
      return false;
    }
  }
  if (opt.cols < 3 || opt.rows < 3) {
    std::cerr << "错误: 棋盘内角点数必须 >= 3\n";
    return false;
  }
  if (opt.square <= 0.0) {
    std::cerr << "错误: --square 必须为正\n";
    return false;
  }
  if (opt.image_paths.empty()) {
    printHelp(argv[0]);
    return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
// 图像收集与角点检测
// ---------------------------------------------------------------------------
bool hasImageExt(const std::string& path) {
  const char* exts[] = {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"};
  const std::size_t dot = path.rfind('.');
  if (dot == std::string::npos) return false;
  std::string ext = path.substr(dot);
  for (char& c : ext) c = static_cast<char>(std::tolower(c));
  for (const char* e : exts) {
    if (ext == e) return true;
  }
  return false;
}

void collectImages(const Options& opt, std::vector<std::string>& files) {
  for (const std::string& p : opt.image_paths) {
    if (cv::haveImageReader(p)) {  // 是图像文件本身
      files.push_back(p);
      continue;
    }
    DIR* dir = opendir(p.c_str());
    if (!dir) {
      std::cerr << "警告: 跳过不存在的路径 " << p << "\n";
      continue;
    }
    dirent* entry;
    while ((entry = readdir(dir)) != nullptr) {
      const std::string name = entry->d_name;
      if (name == "." || name == "..") continue;
      const std::string full = p.back() == '/' ? p + name : p + "/" + name;
      if (hasImageExt(full)) files.push_back(full);
    }
    closedir(dir);
  }
  std::sort(files.begin(), files.end());
}

struct View {
  std::string path;
  cv::Size size;
  std::vector<cv::Point2f> corners;  // 亚像素角点（图像系）
};

bool detectCorners(const cv::Mat& bgr, const cv::Size& pattern, View& view,
                   cv::Mat* debug_out = nullptr) {
  cv::Mat gray;
  if (bgr.channels() == 1) {
    gray = bgr;
  } else {
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  }
  view.size = bgr.size();

  // 首选 SB（sector-based）检测：对模糊/阴影更稳，自带亚像素。
  // 注意 FILTER_QUADS 是经典检测器专用标志，SB 传入会抛异常。
  const int sb_flags = cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_ACCURACY;
  bool found = cv::findChessboardCornersSB(gray, pattern, view.corners, sb_flags);
  if (!found) {
    // 回退经典检测（自适应阈值 + 角点亚像素精化）。
    found = cv::findChessboardCorners(gray, pattern, view.corners,
                                      cv::CALIB_CB_ADAPTIVE_THRESH |
                                          cv::CALIB_CB_NORMALIZE_IMAGE);
    if (found) {
      cv::cornerSubPix(gray, view.corners, cv::Size(11, 11), cv::Size(-1, -1),
                       cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER,
                                        30, 1e-3));
    }
  }
  if (found && debug_out != nullptr) {
    *debug_out = bgr.clone();
    cv::drawChessboardCorners(*debug_out, pattern, view.corners, found);
  }
  return found;
}

// ---------------------------------------------------------------------------
// 标定与误差
// ---------------------------------------------------------------------------
// 4 系数 radtan（k1,k2,p1,p2），k3 固定 0 —— 与 cam_d / loadCameraIntrinsic 一致。
cv::Mat distCoeffs4(const cv::Mat& d_full) {
  cv::Mat d = d_full.reshape(1, 1);
  cv::Mat out = cv::Mat::zeros(1, 4, CV_64F);
  const int n = std::min<int>(4, d.cols);
  for (int i = 0; i < n; ++i) out.at<double>(0, i) = d.at<double>(0, i);
  return out;
}

double viewRms(const std::vector<cv::Point3f>& obj,
               const std::vector<cv::Point2f>& img, const cv::Mat& rvec,
               const cv::Mat& tvec, const cv::Mat& K, const cv::Mat& D) {
  std::vector<cv::Point2f> proj;
  cv::projectPoints(obj, rvec, tvec, K, D, proj);
  double sum2 = 0.0;
  for (std::size_t i = 0; i < proj.size(); ++i) {
    const double dx = proj[i].x - img[i].x;
    const double dy = proj[i].y - img[i].y;
    sum2 += dx * dx + dy * dy;
  }
  return std::sqrt(sum2 / static_cast<double>(proj.size()));
}

struct CalibResult {
  cv::Mat K;
  cv::Mat D;      // 4 系数
  double rms = 0.0;
  std::vector<double> view_rms;  // 与输入 view 顺序一致
};

CalibResult calibrate(const std::vector<View>& views,
                      const std::vector<std::vector<cv::Point3f>>& obj_points) {
  std::vector<std::vector<cv::Point2f>> img_points;
  img_points.reserve(views.size());
  for (const auto& v : views) img_points.push_back(v.corners);

  CalibResult res;
  res.K = cv::Mat::eye(3, 3, CV_64F);
  res.D = cv::Mat::zeros(1, 4, CV_64F);
  std::vector<cv::Mat> rvecs, tvecs;
  res.rms = cv::calibrateCamera(
      obj_points, img_points, views.front().size, res.K, res.D, rvecs, tvecs,
      cv::CALIB_FIX_K3,  // k3 固定 0，与 cam_d 4 系数约定一致
      cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 200, 1e-9));

  res.view_rms.resize(views.size());
  for (std::size_t i = 0; i < views.size(); ++i) {
    res.view_rms[i] = viewRms(obj_points[i], views[i].corners, rvecs[i], tvecs[i],
                              res.K, res.D);
  }
  return res;
}

// 旧标定（OpenCV FileStorage yaml，camera_matrix + dist_coeffs 或平铺键）读取。
bool loadOldCalib(const std::string& path, cv::Mat& K, cv::Mat& D, cv::Size& size) {
  cv::FileStorage fs(path, cv::FileStorage::READ);
  if (!fs.isOpened()) {
    std::cerr << "错误: 无法打开对比文件 " << path << "\n";
    return false;
  }
  K = cv::Mat::eye(3, 3, CV_64F);
  if (!fs["camera_matrix"].empty()) {
    cv::Mat m;
    fs["camera_matrix"] >> m;
    if (m.total() >= 9) m.reshape(1, 3).convertTo(K, CV_64F);
  }
  auto flat = [&](const char* key, double& dst) {
    if (!fs[key].empty()) {
      double v = 0;
      fs[key] >> v;
      dst = v;
      return true;
    }
    return false;
  };
  flat("fx", K.at<double>(0, 0));
  flat("fy", K.at<double>(1, 1));
  flat("cx", K.at<double>(0, 2));
  flat("cy", K.at<double>(1, 2));
  D = cv::Mat::zeros(1, 5, CV_64F);
  if (!fs["dist_coeffs"].empty()) {
    cv::Mat m;
    fs["dist_coeffs"] >> m;
    m = m.reshape(1, 1);
    for (int i = 0; i < std::min<int>(5, m.cols); ++i) D.at<double>(0, i) = m.at<double>(0, i);
  }
  auto setd = [&](int idx, const char* key) {
    double v = 0;
    if (flat(key, v)) D.at<double>(0, idx) = v;
  };
  setd(0, "k1");
  setd(1, "k2");
  setd(2, "p1");
  setd(3, "p2");
  if (!fs["image_width"].empty()) fs["image_width"] >> size.width;
  if (!fs["image_height"].empty()) fs["image_height"] >> size.height;
  return true;
}

// 旧标定逐视 RMS：每视单独 solvePnP 求最优外参再投影（与新标定同口径对比）。
std::vector<double> oldViewRms(const std::vector<View>& views,
                               const std::vector<std::vector<cv::Point3f>>& obj_points,
                               const cv::Mat& K, const cv::Mat& D) {
  std::vector<double> rms(views.size(), -1.0);
  for (std::size_t i = 0; i < views.size(); ++i) {
    cv::Mat rvec, tvec;
    if (!cv::solvePnP(obj_points[i], views[i].corners, K, D, rvec, tvec, false,
                      cv::SOLVEPNP_EPNP)) {
      continue;
    }
    cv::solvePnP(obj_points[i], views[i].corners, K, D, rvec, tvec, true,
                 cv::SOLVEPNP_ITERATIVE);
    rms[i] = viewRms(obj_points[i], views[i].corners, rvec, tvec, K, D);
  }
  return rms;
}

}  // namespace

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------
int main(int argc, char** argv) {
  Options opt;
  if (!parseArgs(argc, argv, opt)) {
    return argc == 1 ? 0 : 1;
  }
  const cv::Size pattern(opt.cols, opt.rows);

  std::cout << "棋盘: " << opt.cols << " x " << opt.rows
            << " 内角点，格子 " << opt.square << " m\n";

  // ---- 收集图像 ----
  std::vector<std::string> files;
  collectImages(opt, files);
  if (files.empty()) {
    std::cerr << "错误: 未找到任何图像文件\n";
    return 1;
  }
  std::cout << "待检测图像 " << files.size() << " 张\n";

  // ---- 角点检测 ----
  std::vector<View> views;
  std::vector<std::vector<cv::Point3f>> obj_points;
  cv::Size first_size;
  int skipped_size_mismatch = 0;
  if (opt.save_debug) {
    cv::utils::fs::createDirectories(opt.out_dir + "/detected");
  }
  for (const auto& f : files) {
    const cv::Mat bgr = cv::imread(f, cv::IMREAD_COLOR);
    if (bgr.empty()) {
      std::cout << "跳过（读取失败）: " << f << "\n";
      continue;
    }
    if (!first_size.area()) first_size = bgr.size();
    if (bgr.size() != first_size) {
      ++skipped_size_mismatch;
      std::cout << "跳过（分辨率不一致 " << bgr.size() << " vs " << first_size << "）: "
                << f << "\n";
      continue;
    }
    View view;
    cv::Mat debug;
    if (!detectCorners(bgr, pattern, view, opt.save_debug ? &debug : nullptr)) {
      std::cout << "未检出棋盘: " << f << "\n";
      continue;
    }
    if (opt.save_debug) {
      const auto slash = f.rfind('/');
      std::string name = slash == std::string::npos ? f : f.substr(slash + 1);
      cv::imwrite(opt.out_dir + "/detected/" + name, debug);
    }
    // 物方坐标：Z=0 平面网格，行优先（drawChessboardCorners/findXXX 的返回顺序）。
    std::vector<cv::Point3f> obj;
    obj.reserve(static_cast<std::size_t>(pattern.area()));
    for (int r = 0; r < pattern.height; ++r) {
      for (int c = 0; c < pattern.width; ++c) {
        obj.emplace_back(c * opt.square, r * opt.square, 0.0f);
      }
    }
    view.path = f;
    views.push_back(std::move(view));
    obj_points.push_back(std::move(obj));
  }
  std::cout << "检出棋盘 " << views.size() << " / " << files.size() << " 张";
  if (skipped_size_mismatch) std::cout << "（另有 " << skipped_size_mismatch << " 张分辨率不一致被跳过）";
  std::cout << "\n";
  if (views.size() < 8) {
    std::cout << "警告: 有效视 < 8 张，结果不可靠；请按 --help 的采集建议补图。\n";
  }
  if (views.empty()) return 1;

  // ---- 标定 ----
  const CalibResult res = calibrate(views, obj_points);

  std::vector<double> sorted = res.view_rms;
  std::sort(sorted.begin(), sorted.end());
  const double median = sorted[sorted.size() / 2];
  std::cout << "\n==== 新标定结果 ====\n"
            << "K = \n"
            << std::fixed << std::setprecision(6)
            << "  [ " << res.K.at<double>(0, 0) << ", 0, " << res.K.at<double>(0, 2) << " ]\n"
            << "  [ 0, " << res.K.at<double>(1, 1) << ", " << res.K.at<double>(1, 2) << " ]\n"
            << "  [ 0, 0, 1 ]\n"
            << "D(k1,k2,p1,p2) = [ " << res.D.at<double>(0, 0) << ", "
            << res.D.at<double>(0, 1) << ", " << res.D.at<double>(0, 2) << ", "
            << res.D.at<double>(0, 3) << " ]\n"
            << "总体 RMS = " << res.rms << " px；逐视 RMS: 中位 " << median
            << "，最大 " << sorted.back() << " px\n";

  // 离群视提示（RMS 显著高于中位数的图大概率是运动模糊/角点误检）。
  bool printed_header = false;
  for (std::size_t i = 0; i < views.size(); ++i) {
    if (res.view_rms[i] > std::max(1.5 * median, median + 0.5)) {
      if (!printed_header) {
        std::cout << "疑似离群视（建议剔除重标）:\n";
        printed_header = true;
      }
      std::cout << "  " << views[i].path << "  rms=" << res.view_rms[i] << " px\n";
    }
  }

  // ---- 与旧标定对比（可选） ----
  if (opt.compare_yaml.empty()) {
    const std::string def = "/home/ywj/git/Super-LIVO/config/camera_intrinsic.yaml";
    std::FILE* fp = std::fopen(def.c_str(), "r");
    if (fp) {
      std::fclose(fp);
      opt.compare_yaml = def;
    }
  }
  if (!opt.compare_yaml.empty()) {
    cv::Mat K_old, D_old;
    cv::Size old_size;
    if (loadOldCalib(opt.compare_yaml, K_old, D_old, old_size)) {
      const auto old_rms = oldViewRms(views, obj_points, K_old, D_old);
      std::vector<double> valid_old;
      for (double r : old_rms) {
        if (r >= 0) valid_old.push_back(r);
      }
      std::sort(valid_old.begin(), valid_old.end());
      if (!valid_old.empty()) {
        double sum_old = 0.0, sum2_old = 0.0;
        int npts = 0;
        for (std::size_t i = 0; i < views.size(); ++i) {
          if (old_rms[i] < 0) continue;
          const double n = static_cast<double>(obj_points[i].size());
          sum_old += old_rms[i] * n;
          sum2_old += old_rms[i] * old_rms[i] * n;
          npts += obj_points[i].size();
        }
        std::cout << "\n==== 旧标定对比（" << opt.compare_yaml << "）====\n"
                  << "旧 K fx/fy/cx/cy = " << K_old.at<double>(0, 0) << "/"
                  << K_old.at<double>(1, 1) << ", " << K_old.at<double>(0, 2) << "/"
                  << K_old.at<double>(1, 2) << "\n"
                  << "旧 D = [ " << D_old.at<double>(0, 0) << ", " << D_old.at<double>(0, 1)
                  << ", " << D_old.at<double>(0, 2) << ", " << D_old.at<double>(0, 3) << " ]"
                  << (old_size.area() && old_size != views.front().size
                          ? "  (注意: 旧标定分辨率 " + std::to_string(old_size.width) + "x" +
                                std::to_string(old_size.height) + " 与当前图像不符!)"
                          : "")
                  << "\n逐视 RMS: 旧 中位 " << valid_old[valid_old.size() / 2] << " / 最大 "
                  << valid_old.back() << "；新 中位 " << median << " / 最大 "
                  << sorted.back() << "\n"
                  << "总 RMS: 旧 " << std::sqrt(sum2_old / npts) << " vs 新 " << res.rms
                  << " px\n";
        // 逐视明细，只打印旧标定显著更差的视。
        std::cout << "旧标定明显更差的视（旧 rms - 新 rms > 0.3 px）:\n";
        int worse = 0;
        for (std::size_t i = 0; i < views.size(); ++i) {
          if (old_rms[i] >= 0 && old_rms[i] - res.view_rms[i] > 0.3) {
            std::cout << "  " << views[i].path << "  旧=" << old_rms[i] << " 新="
                      << res.view_rms[i] << "\n";
            ++worse;
          }
        }
        if (!worse) std::cout << "  （无）\n";
        if (old_size.area() && old_size != views.front().size) {
          std::cout << "提示: 分辨率不一致时畸变系数不可直接换算使用，请按当前分辨率重标。\n";
        }
      }
    }
  }

  // ---- 输出 ----
  cv::utils::fs::createDirectories(opt.out_dir);
  const std::string yaml_path = opt.out_dir + "/camera_intrinsic.yaml";
  {
    cv::FileStorage fs(yaml_path, cv::FileStorage::WRITE);
    const int w = views.front().size.width;
    const int h = views.front().size.height;
    fs << "image_width" << w;
    fs << "image_height" << h;
    fs << "camera_matrix" << res.K;
    // 5 列（末位 k3=0）与现有 config/camera_intrinsic.yaml 形状一致；
    // loadCameraIntrinsic 只取前 4 项。
    cv::Mat d5 = cv::Mat::zeros(1, 5, CV_64F);
    for (int i = 0; i < 4; ++i) d5.at<double>(0, i) = res.D.at<double>(0, i);
    fs << "dist_coeffs" << d5;
    fs << "fx" << res.K.at<double>(0, 0);
    fs << "fy" << res.K.at<double>(1, 1);
    fs << "cx" << res.K.at<double>(0, 2);
    fs << "cy" << res.K.at<double>(1, 2);
    fs << "k1" << res.D.at<double>(0, 0);
    fs << "k2" << res.D.at<double>(0, 1);
    fs << "p1" << res.D.at<double>(0, 2);
    fs << "p2" << res.D.at<double>(0, 3);
    fs << "rms_px" << res.rms;
    fs << "num_views" << static_cast<int>(views.size());
    fs << "board_cols" << opt.cols;
    fs << "board_rows" << opt.rows;
    fs << "board_square_m" << opt.square;
    const auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", std::localtime(&now));
    fs << "calibrated_at" << buf;
  }
  std::cout << "\n已写出 " << yaml_path
            << "（可在 visual_a_*.yaml 的 calib.camera_intrinsic_yaml 指向它）\n"
            << std::fixed << std::setprecision(10)
            << "visual_*_yaml 片段（替换 cam_d 与 cam_fx 等）:\n"
            << "        cam_fx: " << res.K.at<double>(0, 0) << "\n"
            << "        cam_fy: " << res.K.at<double>(1, 1) << "\n"
            << "        cam_cx: " << res.K.at<double>(0, 2) << "\n"
            << "        cam_cy: " << res.K.at<double>(1, 2) << "\n"
            << "        cam_d: [" << res.D.at<double>(0, 0) << ", " << res.D.at<double>(0, 1)
            << ", " << res.D.at<double>(0, 2) << ", " << res.D.at<double>(0, 3) << "]\n";

  // ---- 去畸变预览 ----
  if (opt.save_debug) {
    // 取角点覆盖最好（角点到图像中心最远）的一张做预览。
    std::size_t best = 0;
    double best_score = -1.0;
    for (std::size_t i = 0; i < views.size(); ++i) {
      double score = 0.0;
      for (const auto& c : views[i].corners) {
        score += std::hypot(c.x - views[i].size.width * 0.5,
                            c.y - views[i].size.height * 0.5);
      }
      if (score > best_score) {
        best_score = score;
        best = i;
      }
    }
    const cv::Mat bgr = cv::imread(views[best].path, cv::IMREAD_COLOR);
    if (!bgr.empty()) {
      cv::Mat map1, map2, undist;
      cv::initUndistortRectifyMap(res.K, res.D, cv::Mat(), res.K, bgr.size(),
                                  CV_32FC1, map1, map2);
      cv::remap(bgr, undist, map1, map2, cv::INTER_LINEAR);
      cv::Mat side;
      cv::vconcat(bgr, undist, side);  // 上: 原图，下: 去畸变
      const std::string preview = opt.out_dir + "/undistort_preview.png";
      cv::imwrite(preview, side);
      std::cout << "去畸变预览（上=原图 / 下=新标定去畸变，对照直线是否变直）: "
                << preview << "（样本 " << views[best].path << "）\n";
    }
  }
  return 0;
}
