// Mid360To2D: Livox Mid-360 PointCloud2 -> 2D point cloud (z=0) aligned with the
// BIM-side ifc_interior.py output. Designed so that the resulting PLY can be
// directly fed into ICP/NDT, and the LaserScan can be consumed by AMCL.
#pragma once

#include <cstddef>
#include <string>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>

namespace mid360_to_2d {

class Mid360To2D {
 public:
  Mid360To2D();

  // 设置外参 T(base_link <- livox_frame)。
  // (translation, rotation) 表达 livox_frame 在 base_link 中的位姿；
  // 内部据此构造仿射矩阵，把点从 livox_frame 变换到 base_link（Z 朝天）。
  void setExtrinsic(const Eigen::Vector3f& translation,
                    const Eigen::Quaternionf& rotation);

  // 处理一帧 PointCloud2：
  //   1) ROS PC2 -> PCL XYZ
  //   2) 用外参把点变换到 base_link
  //   3) PassThrough 沿 z 切薄片 [h - dz/2, h + dz/2]
  //   4) 把切片后所有点的 z 置 0（投影到 XY 平面）
  // 返回该帧切片后的 2D 点云副本（供节点立即生成 LaserScan 发布），
  // 同时这些点被累加进内部累积点云供后续 finalize/落盘。
  pcl::PointCloud<pcl::PointXYZ>::Ptr processFrame(
      const sensor_msgs::msg::PointCloud2& msg,
      float slice_height_m,
      float slice_thickness_m);

  // 累积完毕后调用：
  //   - VoxelGrid 体素下采样到 voxel_size_m
  //   - StatisticalOutlierRemoval 剔除孤立噪点
  // 处理结果就地替换累积点云。
  void finalize(float voxel_size_m, int sor_k, float sor_std_mul);

  // 写 ASCII PLY，格式与 BIM 端 ifc_interior.py 输出完全一致：
  // 仅 x,y,z 三个 float 属性，z 全为 0。
  bool savePLY(const std::string& path) const;

  // 用 OpenCV 渲染一张等比例 PNG 预览：
  // 白底 + 1m 灰网格 + 黑点 + 红色 1m 比例尺 + 顶部 bbox 文字。
  // 风格与 bim_inner_h1.0.png 对齐，便于肉眼直接对比。
  bool renderPNG(const std::string& path, float px_per_m = 80.0f) const;

  // 把一帧 2D 点云（z=0）转成 sensor_msgs::LaserScan：
  // 按角度均匀分箱，每箱记录命中点的最近距离；空箱记为 +inf。
  // 静态方法，节点对单帧调用即可实时发布。
  static sensor_msgs::msg::LaserScan toLaserScan(
      const pcl::PointCloud<pcl::PointXYZ>& cloud,
      const std_msgs::msg::Header& header,
      float angle_min, float angle_max, float angle_increment,
      float range_min, float range_max);

  // 当前累积点云只读访问。
  const pcl::PointCloud<pcl::PointXYZ>& cloud() const { return *accum_; }

  // 累积点云点数。
  std::size_t size() const;

 private:
  // base_link <- livox_frame 仿射变换；processFrame() 内部用。
  Eigen::Affine3f T_base_lidar_;

  // 累积所有帧切片后的 2D 点；finalize() 在其上做体素/SOR。
  pcl::PointCloud<pcl::PointXYZ>::Ptr accum_;
};

}  // namespace mid360_to_2d
