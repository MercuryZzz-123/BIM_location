#include "mid360_to_2d/mid360_to_2d.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <limits>

#include <opencv2/opencv.hpp>
#include <pcl/common/transforms.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>

namespace mid360_to_2d {

Mid360To2D::Mid360To2D()
    : T_base_lidar_(Eigen::Affine3f::Identity()),
      accum_(new pcl::PointCloud<pcl::PointXYZ>) {}

void Mid360To2D::setExtrinsic(const Eigen::Vector3f& translation,
                              const Eigen::Quaternionf& rotation) {
  // 构造 base_link <- livox_frame 仿射：p_base = R * p_lidar + t
  T_base_lidar_ = Eigen::Affine3f::Identity();
  T_base_lidar_.linear() = rotation.normalized().toRotationMatrix();
  T_base_lidar_.translation() = translation;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr Mid360To2D::processFrame(
    const sensor_msgs::msg::PointCloud2& msg,
    float slice_height_m,
    float slice_thickness_m) {
  // 1) ROS PC2 -> PCL XYZ（pcl_conversions 按字段名匹配，自动忽略 tag/line/timestamp）
  pcl::PointCloud<pcl::PointXYZ>::Ptr in(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::fromROSMsg(msg, *in);

  // 2) 应用外参，把点从 livox_frame 变换到 base_link
  pcl::PointCloud<pcl::PointXYZ>::Ptr in_base(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::transformPointCloud(*in, *in_base, T_base_lidar_);

  // 3) 沿 z 切薄片
  const float zlo = slice_height_m - 0.5f * slice_thickness_m;
  const float zhi = slice_height_m + 0.5f * slice_thickness_m;
  pcl::PointCloud<pcl::PointXYZ>::Ptr sliced(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PassThrough<pcl::PointXYZ> pass;
  pass.setInputCloud(in_base);
  pass.setFilterFieldName("z");
  pass.setFilterLimits(zlo, zhi);
  pass.filter(*sliced);

  // 4) 投影到 XY 平面（z := 0）
  for (auto& p : sliced->points) p.z = 0.0f;
  sliced->is_dense = true;

  // 累积
  *accum_ += *sliced;
  return sliced;
}

void Mid360To2D::finalize(float voxel_size_m, int sor_k, float sor_std_mul) {
  if (!accum_ || accum_->empty()) return;

  // VoxelGrid 下采样：xy 用配置体素，z 任意（点云已 z=0）
  pcl::PointCloud<pcl::PointXYZ>::Ptr v(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::VoxelGrid<pcl::PointXYZ> vg;
  vg.setInputCloud(accum_);
  vg.setLeafSize(voxel_size_m, voxel_size_m, 1.0f);
  vg.filter(*v);

  // SOR 剔除孤立点
  pcl::PointCloud<pcl::PointXYZ>::Ptr s(new pcl::PointCloud<pcl::PointXYZ>);
  if (sor_k > 0 && v->size() > static_cast<std::size_t>(sor_k) + 1) {
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(v);
    sor.setMeanK(sor_k);
    sor.setStddevMulThresh(sor_std_mul);
    sor.filter(*s);
  } else {
    s = v;
  }
  accum_ = s;
}

std::size_t Mid360To2D::size() const { return accum_ ? accum_->size() : 0; }

bool Mid360To2D::savePLY(const std::string& path) const {
  std::ofstream f(path);
  if (!f) return false;
  const std::size_t n = accum_->size();
  f << "ply\nformat ascii 1.0\n";
  f << "element vertex " << n << "\n";
  f << "property float x\nproperty float y\nproperty float z\n";
  f << "end_header\n";
  f << std::fixed << std::setprecision(6);
  for (const auto& p : accum_->points) {
    f << p.x << " " << p.y << " 0.000000\n";
  }
  return true;
}

bool Mid360To2D::renderPNG(const std::string& path, float px_per_m) const {
  if (!accum_ || accum_->empty()) {
    cv::Mat blank(600, 800, CV_8UC3, cv::Scalar(255, 255, 255));
    return cv::imwrite(path, blank);
  }
  // bbox
  float xmin = std::numeric_limits<float>::infinity();
  float ymin = std::numeric_limits<float>::infinity();
  float xmax = -xmin;
  float ymax = -ymin;
  for (const auto& p : accum_->points) {
    xmin = std::min(xmin, p.x);
    xmax = std::max(xmax, p.x);
    ymin = std::min(ymin, p.y);
    ymax = std::max(ymax, p.y);
  }
  const int margin = 30;
  const int W = static_cast<int>(std::ceil((xmax - xmin) * px_per_m)) + margin * 2;
  const int H = static_cast<int>(std::ceil((ymax - ymin) * px_per_m)) + margin * 2;
  cv::Mat im(H, W, CV_8UC3, cv::Scalar(255, 255, 255));

  // world->pixel：x 朝右、y 朝上（图像 y 翻转）
  auto to_px = [&](float x, float y, int& px, int& py) {
    px = static_cast<int>((x - xmin) * px_per_m) + margin;
    py = H - margin - static_cast<int>((y - ymin) * px_per_m);
  };

  // 1m 网格
  const cv::Scalar grid(240, 240, 240);
  for (float xs = std::floor(xmin); xs <= xmax; xs += 1.0f) {
    int px, py; to_px(xs, ymin, px, py);
    cv::line(im, {px, margin}, {px, H - margin}, grid, 1);
  }
  for (float ys = std::floor(ymin); ys <= ymax; ys += 1.0f) {
    int px, py; to_px(xmin, ys, px, py);
    cv::line(im, {margin, py}, {W - margin, py}, grid, 1);
  }

  // 点
  for (const auto& p : accum_->points) {
    int px, py; to_px(p.x, p.y, px, py);
    if (px >= 0 && px < W && py >= 0 && py < H) {
      cv::circle(im, {px, py}, 1, {0, 0, 0}, cv::FILLED);
    }
  }

  // 框
  cv::rectangle(im, {margin, margin}, {W - margin, H - margin},
                cv::Scalar(120, 120, 120), 1);

  // 1m 比例尺
  const int bar_y = H - 10;
  cv::line(im, {margin, bar_y}, {margin + static_cast<int>(px_per_m), bar_y},
           {0, 0, 255}, 3);
  cv::putText(im, "1 m", {margin + static_cast<int>(px_per_m) + 6, bar_y - 2},
              cv::FONT_HERSHEY_SIMPLEX, 0.5, {0, 0, 255}, 1);

  // 文字
  char buf[256];
  std::snprintf(buf, sizeof(buf),
                "pts=%zu  bbox=[%.2f,%.2f]-[%.2f,%.2f] m  (Mid-360 2D)",
                accum_->size(), xmin, ymin, xmax, ymax);
  cv::putText(im, buf, {margin, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.45,
              {0, 0, 0}, 1);

  return cv::imwrite(path, im);
}

sensor_msgs::msg::LaserScan Mid360To2D::toLaserScan(
    const pcl::PointCloud<pcl::PointXYZ>& cloud,
    const std_msgs::msg::Header& header,
    float angle_min, float angle_max, float angle_increment,
    float range_min, float range_max) {
  sensor_msgs::msg::LaserScan scan;
  scan.header = header;
  scan.angle_min = angle_min;
  scan.angle_max = angle_max;
  scan.angle_increment = angle_increment;
  scan.time_increment = 0.0f;
  scan.scan_time = 0.1f;  // Mid-360 ~10Hz 的名义值
  scan.range_min = range_min;
  scan.range_max = range_max;

  const int n = std::max(1,
      static_cast<int>(std::round((angle_max - angle_min) / angle_increment)));
  scan.ranges.assign(n, std::numeric_limits<float>::infinity());

  for (const auto& p : cloud.points) {
    const float r = std::sqrt(p.x * p.x + p.y * p.y);
    if (r < range_min || r > range_max) continue;
    const float a = std::atan2(p.y, p.x);
    if (a < angle_min || a >= angle_max) continue;
    const int idx = static_cast<int>((a - angle_min) / angle_increment);
    if (idx < 0 || idx >= n) continue;
    if (r < scan.ranges[idx]) scan.ranges[idx] = r;
  }
  return scan;
}

}  // namespace mid360_to_2d
