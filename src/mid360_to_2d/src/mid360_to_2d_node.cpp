// ROS2 节点：订阅 /livox/lidar，每帧产出 /scan_2d，并在累积到 N 帧后落盘 PLY+PNG。
#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "mid360_to_2d/mid360_to_2d.hpp"

class Mid360To2DNode : public rclcpp::Node {
 public:
  Mid360To2DNode() : Node("mid360_to_2d") {
    // ----- 输入 / 输出 -----
    input_topic_ = declare_parameter<std::string>("input.topic", "/livox/lidar");
    scan_topic_  = declare_parameter<std::string>("output.laserscan_topic", "/scan_2d");
    base_frame_  = declare_parameter<std::string>("output.frame_id", "base_link");
    ply_path_    = declare_parameter<std::string>("output.ply_path",
                                                   "/home/zyj/amcl_bim_work/mid360_init2_2d.ply");
    png_path_    = declare_parameter<std::string>("output.png_path",
                                                   "/home/zyj/amcl_bim_work/mid360_init2_2d.png");

    // ----- 切片 / 体素 / 离群点 -----
    slice_h_      = declare_parameter<double>("slice.height_m", 1.0);
    slice_dz_     = declare_parameter<double>("slice.thickness_m", 0.10);
    voxel_        = declare_parameter<double>("voxel.size_m", 0.02);
    sor_k_        = declare_parameter<int>("outlier.k", 20);
    sor_std_      = declare_parameter<double>("outlier.std_mul", 1.0);
    target_frames_= declare_parameter<int>("accumulate.n_frames", 170);

    // ----- LaserScan -----
    angle_min_  = declare_parameter<double>("laserscan.angle_min_rad", -M_PI);
    angle_max_  = declare_parameter<double>("laserscan.angle_max_rad",  M_PI);
    angle_inc_  = declare_parameter<double>("laserscan.angle_increment_rad", 0.005);
    range_min_  = declare_parameter<double>("laserscan.range_min_m", 0.1);
    range_max_  = declare_parameter<double>("laserscan.range_max_m", 40.0);

    // ----- 渲染 -----
    px_per_m_   = declare_parameter<double>("render.px_per_m", 80.0);

    // ----- 外参（默认值来自 init2 bag 的 /tf_static）-----
    const double tx = declare_parameter<double>("extrinsic.x_m", 0.12057);
    const double ty = declare_parameter<double>("extrinsic.y_m", 0.02329);
    const double tz = declare_parameter<double>("extrinsic.z_m", 0.30881);
    const double qx = declare_parameter<double>("extrinsic.qx", 0.0);
    const double qy = declare_parameter<double>("extrinsic.qy", 0.254178);
    const double qz = declare_parameter<double>("extrinsic.qz", 0.0);
    const double qw = declare_parameter<double>("extrinsic.qw", 0.967158);
    processor_.setExtrinsic(
        Eigen::Vector3f(static_cast<float>(tx),
                        static_cast<float>(ty),
                        static_cast<float>(tz)),
        Eigen::Quaternionf(static_cast<float>(qw),
                           static_cast<float>(qx),
                           static_cast<float>(qy),
                           static_cast<float>(qz)));

    pub_ = create_publisher<sensor_msgs::msg::LaserScan>(scan_topic_, 10);

    // bag 里 /livox/lidar 的发布 QoS 是 RELIABLE，订阅也用 RELIABLE 保证不丢帧
    rclcpp::QoS sub_qos = rclcpp::QoS(rclcpp::KeepLast(50)).reliable();
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, sub_qos,
        std::bind(&Mid360To2DNode::onCloud, this, std::placeholders::_1));

    // Watchdog：周期检查是否已 N 秒无新帧，到了就用现有数据 finalize 落盘
    last_msg_time_ = now();
    watchdog_ = create_wall_timer(
        std::chrono::milliseconds(500),
        std::bind(&Mid360To2DNode::onTick, this));

    RCLCPP_INFO(get_logger(),
        "mid360_to_2d ready: sub=%s pub=%s slice=%.2f±%.2fm voxel=%.3fm target=%d frames",
        input_topic_.c_str(), scan_topic_.c_str(),
        slice_h_, slice_dz_ / 2.0, voxel_, target_frames_);
  }

 private:
  // 把累积点云做体素/SOR 后写 PLY+PNG。saved_ 防重入。
  void finalizeAndSave(const char* reason) {
    if (saved_) return;
    RCLCPP_INFO(get_logger(), "finalize triggered: %s (accum=%zu)",
                reason, processor_.size());
    processor_.finalize(static_cast<float>(voxel_), sor_k_,
                        static_cast<float>(sor_std_));
    RCLCPP_INFO(get_logger(), "after voxel+SOR: %zu points",
                processor_.size());
    if (processor_.savePLY(ply_path_)) {
      RCLCPP_INFO(get_logger(), "wrote PLY: %s", ply_path_.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "savePLY failed");
    }
    if (processor_.renderPNG(png_path_, static_cast<float>(px_per_m_))) {
      RCLCPP_INFO(get_logger(), "wrote PNG: %s", png_path_.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "renderPNG failed");
    }
    saved_ = true;
  }

  // Watchdog 周期回调：bag 已经播完、长时间没新帧就用已有数据 finalize
  void onTick() {
    if (saved_ || frame_count_ == 0) return;
    const double idle_s = (now() - last_msg_time_).seconds();
    if (idle_s > idle_timeout_s_) {
      char reason[128];
      std::snprintf(reason, sizeof(reason),
                    "idle %.1fs > %.1fs, got %d frames",
                    idle_s, idle_timeout_s_, frame_count_);
      finalizeAndSave(reason);
    }
  }

  // 每帧回调：处理 -> 发布 LaserScan -> 累积满 N 帧后 finalize 并落盘
  void onCloud(sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    if (saved_) return;
    last_msg_time_ = now();

    auto sliced = processor_.processFrame(
        *msg, static_cast<float>(slice_h_), static_cast<float>(slice_dz_));

    // 该帧的 2D 点云立刻转 LaserScan 发布（实时下游可消费）
    std_msgs::msg::Header header = msg->header;
    header.frame_id = base_frame_;
    auto scan = mid360_to_2d::Mid360To2D::toLaserScan(
        *sliced, header,
        angle_min_, angle_max_, angle_inc_, range_min_, range_max_);
    pub_->publish(scan);

    ++frame_count_;
    if (frame_count_ % 10 == 0 || frame_count_ == 1) {
      RCLCPP_INFO(get_logger(), "accumulated %d/%d frames, accum size=%zu",
                  frame_count_, target_frames_, processor_.size());
    }
    if (frame_count_ >= target_frames_) {
      finalizeAndSave("frame count reached target");
    }
  }

  // 参数
  std::string input_topic_, scan_topic_, base_frame_, ply_path_, png_path_;
  double slice_h_, slice_dz_, voxel_, sor_std_;
  int sor_k_, target_frames_;
  double angle_min_, angle_max_, angle_inc_, range_min_, range_max_;
  double px_per_m_;

  mid360_to_2d::Mid360To2D processor_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::Time last_msg_time_;
  double idle_timeout_s_ = 3.0;  // bag 播完 / 数据中断兜底
  int frame_count_ = 0;
  bool saved_ = false;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Mid360To2DNode>());
  rclcpp::shutdown();
  return 0;
}
