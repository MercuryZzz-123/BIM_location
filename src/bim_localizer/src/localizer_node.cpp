#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "bim_msgs/msg/localization_status.hpp"
#include "bim_msgs/msg/state_info.hpp"
#include "cnpy.h"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nlohmann/json.hpp"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace fs = std::filesystem;
using json = nlohmann::json;
using LocalizationStatusMsg = bim_msgs::msg::LocalizationStatus;
using StateInfoMsg = bim_msgs::msg::StateInfo;

namespace
{
constexpr const char * kLidarFrame = "livox_frame";
constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kLargeCovariance = 1.0e6;
constexpr size_t kMinIcpCorrespondences = 50U;

using MatrixXu8 = Eigen::Matrix<uint8_t, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
using MatrixXfRow = Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Params
{
  std::string init_source;
  Pose2D initial_pose;
  std::string initial_pose_topic;

  std::string bim_data_dir;
  bool load_l_map{true};
  bool load_g_dist{true};
  bool load_g_occ{true};
  bool load_r_map{true};
  bool load_c_map{false};
  bool load_d_map{false};

  double z_floor_m{0.20};
  double z_ceiling_m{2.50};
  std::string z_frame{"livox"};
  double r_min_m{0.5};
  double r_max_m{12.0};
  double voxel_size_m{0.10};

  int icp_max_iter{10};
  double max_correspondence_m{0.50};
  double convergence_xy_m{1.0e-4};
  double convergence_yaw_rad{1.0e-4};
  double l_map_grid_cell_m{0.50};
  bool motion_prior_enable{false};
  double motion_prior_xy_sigma_m{0.20};
  double motion_prior_yaw_sigma_rad{0.10};

  double inlier_dist_m{0.30};
  double inlier_ratio_thresh{0.50};
  double mean_residual_thresh_m{0.15};
  double cov_trace_thresh{0.05};
  double free_space_consistency_thresh{0.85};
  double free_space_safe_dist_m{0.20};
  double free_space_ray_step_m{0.10};
  double free_space_ray_endpoint_margin_m{0.20};
  double free_space_ray_safe_dist_m{0.05};
  int free_space_ray_max_rays{512};
  std::string inlier_ratio_denominator{"input_points"};
  std::string free_space_mode{"endpoint_distance"};

  int n_lost_frames{5};
  int n_recover_frames{3};
  double max_lost_seconds{30.0};
  bool first_frame_grace{true};

  bool enable_layer1{true};
  double layer1_xy_range_m{0.5};
  double layer1_yaw_range_deg{15.0};
  bool enable_layer2{true};
  int layer2_seeds{200};
  bool enable_layer3{false};

  bool imu_enable{false};
  std::string imu_topic{"/livox/imu"};
  double imu_buffer_seconds{5.0};
  double imu_max_time_gap_s{0.20};

  double velocity_lpf_alpha{0.3};
  double max_velocity_xy_mps{2.0};
  double max_velocity_yaw_rad_s{1.5};
  bool predict_use_imu_yaw{false};

  bool deskew_yaw_only{false};

  std::string publish_mode;
  std::string parent_frame;
  std::string child_frame;
  double tf_publish_rate_hz{10.0};
  bool freeze_on_lost{true};

  double status_publish_rate_hz{5.0};
  double state_publish_rate_hz{1.0};

  bool odom_publish{true};
  std::string odom_topic{"/bim/odom"};
  double odom_publish_rate_hz{10.0};
  double odom_twist_covariance_xy{0.25};
  double odom_twist_covariance_yaw{0.25};

  bool output_write_debug_csv{false};
  std::string output_debug_csv_path;
};

struct LineSegment
{
  Eigen::Vector2d p1{0.0, 0.0};
  Eigen::Vector2d p2{0.0, 0.0};
  Eigen::Vector2d normal{0.0, 1.0};
  double length{0.0};
};

struct FloatGrid
{
  MatrixXfRow values;
  Eigen::Vector2d origin{0.0, 0.0};
  double resolution{0.0};
  size_t height{0U};
  size_t width{0U};

  std::optional<float> value_at(double x, double y) const
  {
    if (resolution <= 0.0 || height == 0U || width == 0U) {
      return std::nullopt;
    }
    const int col = static_cast<int>(std::floor((x - origin.x()) / resolution));
    const int row = static_cast<int>(std::floor((y - origin.y()) / resolution));
    if (row < 0 || col < 0 || row >= static_cast<int>(height) ||
      col >= static_cast<int>(width))
    {
      return std::nullopt;
    }
    return values(row, col);
  }
};

struct OccGrid
{
  MatrixXu8 values;
  Eigen::Vector2d origin{0.0, 0.0};
  double resolution{0.0};
  size_t height{0U};
  size_t width{0U};

  bool is_free(double x, double y) const
  {
    if (resolution <= 0.0 || height == 0U || width == 0U) {
      return false;
    }
    const int col = static_cast<int>(std::floor((x - origin.x()) / resolution));
    const int row = static_cast<int>(std::floor((y - origin.y()) / resolution));
    if (row < 0 || col < 0 || row >= static_cast<int>(height) ||
      col >= static_cast<int>(width))
    {
      return false;
    }
    return values(row, col) == 0U;
  }
};

struct Room
{
  int id{0};
  std::vector<Eigen::Vector2d> polygon;
};

struct IcpStats
{
  size_t correspondences{0U};
  double mean_abs_residual{std::numeric_limits<double>::infinity()};
  double sum_sq_residual{0.0};
  Eigen::Matrix3d hessian{Eigen::Matrix3d::Zero()};
  Eigen::Vector3d gradient{Eigen::Vector3d::Zero()};
  std::vector<double> abs_residuals;
};

struct IcpResult
{
  bool success{false};
  Pose2D pose;
  size_t input_points{0U};
  size_t correspondences{0U};
  int iterations{0};
  double mean_abs_residual{std::numeric_limits<double>::infinity()};
  Eigen::Matrix3d covariance{Eigen::Matrix3d::Identity() * kLargeCovariance};
  std::vector<double> abs_residuals;
  std::string failure_reason;
};

struct QualityMetric
{
  bool success{false};
  int failed_count{4};
  double inlier_ratio{0.0};
  double mean_residual_m{std::numeric_limits<double>::infinity()};
  double cov_trace{std::numeric_limits<double>::infinity()};
  double free_space_consistency{0.0};
  double confidence{0.0};
  std::string failure_reason;
};

struct ImuSample
{
  rclcpp::Time stamp;
  double yaw_rate_rad_s{0.0};
  double yaw_rad{0.0};
};

struct PointFieldLayout
{
  uint32_t x_offset{0U};
  uint32_t y_offset{0U};
  uint32_t z_offset{0U};
  uint32_t timestamp_offset{0U};
  uint8_t timestamp_datatype{0U};
};

double normalize_angle(double angle)
{
  angle = std::fmod(angle + kPi, kTwoPi);
  if (angle < 0.0) {
    angle += kTwoPi;
  }
  return angle - kPi;
}

double angle_delta(double to, double from)
{
  return normalize_angle(to - from);
}

Eigen::Vector2d rotate2d(const Eigen::Vector2d & point, double yaw)
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  return Eigen::Vector2d(c * point.x() - s * point.y(), s * point.x() + c * point.y());
}

Eigen::Vector2d transform_point(const Pose2D & pose, const Eigen::Vector2d & local)
{
  const Eigen::Vector2d rotated = rotate2d(local, pose.yaw);
  return Eigen::Vector2d(rotated.x() + pose.x, rotated.y() + pose.y);
}

double yaw_from_quaternion(const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

geometry_msgs::msg::Quaternion quaternion_from_yaw(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw * 0.5);
  q.w = std::cos(yaw * 0.5);
  return q;
}

std::chrono::nanoseconds period_from_hz(double hz, const std::string & name)
{
  if (!(hz > 0.0) || !std::isfinite(hz)) {
    throw std::runtime_error(name + " must be > 0");
  }
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / hz));
}

std::string path_string(const fs::path & path)
{
  if (!fs::exists(path)) {
    throw std::runtime_error("missing required file: " + path.string());
  }
  return path.string();
}

json load_json(const fs::path & path)
{
  std::ifstream in(path_string(path));
  if (!in) {
    throw std::runtime_error("failed to open json: " + path.string());
  }
  json value;
  in >> value;
  return value;
}

const cnpy::NpyArray & require_array(const cnpy::npz_t & archive, const std::string & name)
{
  const auto iter = archive.find(name);
  if (iter == archive.end()) {
    throw std::runtime_error("missing npz field: " + name);
  }
  return iter->second;
}

void require_rank(const cnpy::NpyArray & arr, const std::string & name, size_t rank)
{
  if (arr.shape.size() != rank) {
    throw std::runtime_error(name + " rank mismatch");
  }
  if (arr.fortran_order) {
    throw std::runtime_error(name + " uses fortran_order arrays");
  }
}

void require_word_size(const cnpy::NpyArray & arr, const std::string & name, size_t bytes)
{
  if (arr.word_size != bytes) {
    throw std::runtime_error(name + " dtype size mismatch");
  }
}

void require_shape_1d(
  const cnpy::NpyArray & arr, const std::string & name, size_t n, size_t bytes)
{
  require_rank(arr, name, 1);
  require_word_size(arr, name, bytes);
  if (arr.shape[0] != n) {
    throw std::runtime_error(name + " length mismatch");
  }
}

void require_shape_2d(
  const cnpy::NpyArray & arr, const std::string & name, size_t cols, size_t bytes)
{
  require_rank(arr, name, 2);
  require_word_size(arr, name, bytes);
  if (arr.shape[1] != cols) {
    throw std::runtime_error(name + " column mismatch");
  }
}

float scalar_float(const cnpy::NpyArray & arr, const std::string & name)
{
  require_word_size(arr, name, sizeof(float));
  if (arr.shape.empty()) {
    return arr.data<float>()[0];
  }
  if (arr.shape.size() == 1U && arr.shape[0] == 1U) {
    return arr.data<float>()[0];
  }
  throw std::runtime_error(name + " scalar shape mismatch");
}

int64_t pack_cell_key(int ix, int iy)
{
  const uint64_t key =
    (static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32U) |
    static_cast<uint32_t>(iy);
  return static_cast<int64_t>(key);
}

int grid_index(double value, double cell_m)
{
  return static_cast<int>(std::floor(value / cell_m));
}

std::vector<std::pair<int, int>> cells_for_segment(
  const Eigen::Vector2d & p1, const Eigen::Vector2d & p2, double cell_m)
{
  std::vector<std::pair<int, int>> cells;
  int ix = grid_index(p1.x(), cell_m);
  int iy = grid_index(p1.y(), cell_m);
  const int ix_end = grid_index(p2.x(), cell_m);
  const int iy_end = grid_index(p2.y(), cell_m);
  cells.emplace_back(ix, iy);

  const double dx = p2.x() - p1.x();
  const double dy = p2.y() - p1.y();
  const int step_x = (dx > 0.0) ? 1 : ((dx < 0.0) ? -1 : 0);
  const int step_y = (dy > 0.0) ? 1 : ((dy < 0.0) ? -1 : 0);
  const double inf = std::numeric_limits<double>::infinity();
  const double t_delta_x = step_x == 0 ? inf : std::abs(cell_m / dx);
  const double t_delta_y = step_y == 0 ? inf : std::abs(cell_m / dy);

  const double next_x_boundary =
    step_x > 0 ? (static_cast<double>(ix) + 1.0) * cell_m :
    static_cast<double>(ix) * cell_m;
  const double next_y_boundary =
    step_y > 0 ? (static_cast<double>(iy) + 1.0) * cell_m :
    static_cast<double>(iy) * cell_m;
  double t_max_x = step_x == 0 ? inf : (next_x_boundary - p1.x()) / dx;
  double t_max_y = step_y == 0 ? inf : (next_y_boundary - p1.y()) / dy;
  if (t_max_x < 0.0) {
    t_max_x = 0.0;
  }
  if (t_max_y < 0.0) {
    t_max_y = 0.0;
  }

  const int max_steps = std::abs(ix_end - ix) + std::abs(iy_end - iy) + 4;
  for (int steps = 0; (ix != ix_end || iy != iy_end) && steps < max_steps; ++steps) {
    if (t_max_x < t_max_y) {
      ix += step_x;
      t_max_x += t_delta_x;
    } else if (t_max_y < t_max_x) {
      iy += step_y;
      t_max_y += t_delta_y;
    } else {
      ix += step_x;
      iy += step_y;
      t_max_x += t_delta_x;
      t_max_y += t_delta_y;
    }
    if (cells.empty() || cells.back().first != ix || cells.back().second != iy) {
      cells.emplace_back(ix, iy);
    }
  }
  return cells;
}

bool point_in_polygon(const Eigen::Vector2d & point, const std::vector<Eigen::Vector2d> & polygon)
{
  if (polygon.size() < 3U) {
    return false;
  }
  bool inside = false;
  for (size_t i = 0U, j = polygon.size() - 1U; i < polygon.size(); j = i++) {
    const Eigen::Vector2d & a = polygon[i];
    const Eigen::Vector2d & b = polygon[j];
    const double dy = b.y() - a.y();
    if (std::abs(dy) <= std::numeric_limits<double>::epsilon()) {
      continue;
    }
    const bool crosses = ((a.y() > point.y()) != (b.y() > point.y())) &&
      (point.x() < (b.x() - a.x()) * (point.y() - a.y()) / dy + a.x());
    if (crosses) {
      inside = !inside;
    }
  }
  return inside;
}

std::string state_name(uint8_t state)
{
  if (state == StateInfoMsg::STATE_WAITING_INIT) {
    return "WAITING_INIT";
  }
  if (state == StateInfoMsg::STATE_TRACKING) {
    return "TRACKING";
  }
  if (state == StateInfoMsg::STATE_LOST) {
    return "LOST";
  }
  return "UNKNOWN";
}

std::string status_name(uint8_t status)
{
  if (status == LocalizationStatusMsg::STATUS_SUCCESS) {
    return "SUCCESS";
  }
  if (status == LocalizationStatusMsg::STATUS_AMBIGUOUS) {
    return "AMBIGUOUS";
  }
  if (status == LocalizationStatusMsg::STATUS_FAILURE) {
    return "FAILURE";
  }
  return "UNKNOWN";
}

std::optional<uint32_t> field_offset(
  const sensor_msgs::msg::PointCloud2 & msg, const std::string & name, uint8_t datatype)
{
  for (const auto & field : msg.fields) {
    if (field.name == name && field.datatype == datatype && field.count == 1U) {
      return field.offset;
    }
  }
  return std::nullopt;
}

std::optional<PointFieldLayout> point_field_layout(const sensor_msgs::msg::PointCloud2 & msg)
{
  const auto x = field_offset(msg, "x", sensor_msgs::msg::PointField::FLOAT32);
  const auto y = field_offset(msg, "y", sensor_msgs::msg::PointField::FLOAT32);
  const auto z = field_offset(msg, "z", sensor_msgs::msg::PointField::FLOAT32);
  if (!x.has_value() || !y.has_value() || !z.has_value()) {
    return std::nullopt;
  }

  PointFieldLayout layout;
  layout.x_offset = *x;
  layout.y_offset = *y;
  layout.z_offset = *z;
  for (const auto & field : msg.fields) {
    if (field.name == "timestamp" && field.count == 1U) {
      if (field.datatype == sensor_msgs::msg::PointField::FLOAT64 ||
        field.datatype == sensor_msgs::msg::PointField::FLOAT32)
      {
        layout.timestamp_offset = field.offset;
        layout.timestamp_datatype = field.datatype;
        return layout;
      }
    }
  }
  return std::nullopt;
}

template<typename T>
std::optional<T> read_point_field(
  const sensor_msgs::msg::PointCloud2 & msg, size_t point_offset, uint32_t field_offset)
{
  const size_t offset = point_offset + static_cast<size_t>(field_offset);
  if (offset + sizeof(T) > msg.data.size()) {
    return std::nullopt;
  }
  T value;
  std::memcpy(&value, msg.data.data() + offset, sizeof(T));
  return value;
}

}  // namespace

class BimLocalizerNode : public rclcpp::Node
{
public:
  BimLocalizerNode()
  : rclcpp::Node("bim_localizer"), start_time_(now()), last_transition_time_(start_time_)
  {
    params_ = load_params();
    validate_params();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, true);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    load_artifacts();
    build_l_map_grid();
    wait_for_static_transform();

    create_ros_interfaces();
    initialize_state_from_params();
    open_debug_csv();

    RCLCPP_INFO(get_logger(), "bim_localizer ready; waiting for /livox/lidar");
  }

private:
  Params load_params()
  {
    Params params;
    params.init_source = declare_parameter<std::string>("init.init_source", "yaml");
    params.initial_pose.x = declare_parameter<double>("init.initial_pose.x", 0.0);
    params.initial_pose.y = declare_parameter<double>("init.initial_pose.y", 0.0);
    params.initial_pose.yaw =
      normalize_angle(declare_parameter<double>("init.initial_pose.yaw_rad", 0.0));
    params.initial_pose_topic =
      declare_parameter<std::string>("init.initial_pose_topic", "/bim/init_pose");

    params.bim_data_dir = declare_parameter<std::string>(
      "data.bim_data_dir", "/home/zyj/bim_ws/bim_offline/output");
    params.load_l_map = declare_parameter<bool>("data.load_l_map", true);
    params.load_g_dist = declare_parameter<bool>("data.load_g_dist", true);
    params.load_g_occ = declare_parameter<bool>("data.load_g_occ", true);
    params.load_r_map = declare_parameter<bool>("data.load_r_map", true);
    params.load_c_map = declare_parameter<bool>("data.load_c_map", false);
    params.load_d_map = declare_parameter<bool>("data.load_d_map", false);

    params.z_floor_m = declare_parameter<double>("filter.z_floor_m", 0.20);
    params.z_ceiling_m = declare_parameter<double>("filter.z_ceiling_m", 2.50);
    params.z_frame = declare_parameter<std::string>("filter.z_frame", "livox");
    params.r_min_m = declare_parameter<double>("filter.r_min_m", 0.5);
    params.r_max_m = declare_parameter<double>("filter.r_max_m", 12.0);
    params.voxel_size_m = declare_parameter<double>("filter.voxel_size_m", 0.10);

    params.icp_max_iter = declare_parameter<int>("icp.max_iter", 10);
    params.max_correspondence_m =
      declare_parameter<double>("icp.max_correspondence_m", 0.50);
    params.convergence_xy_m = declare_parameter<double>("icp.convergence_xy_m", 1.0e-4);
    params.convergence_yaw_rad =
      declare_parameter<double>("icp.convergence_yaw_rad", 1.0e-4);
    params.l_map_grid_cell_m =
      declare_parameter<double>("icp.l_map_grid_cell_m", 0.50);
    params.motion_prior_enable =
      declare_parameter<bool>("icp.motion_prior_enable", false);
    params.motion_prior_xy_sigma_m =
      declare_parameter<double>("icp.motion_prior_xy_sigma_m", 0.20);
    params.motion_prior_yaw_sigma_rad =
      declare_parameter<double>("icp.motion_prior_yaw_sigma_rad", 0.10);

    params.inlier_dist_m = declare_parameter<double>("quality.inlier_dist_m", 0.30);
    params.inlier_ratio_thresh =
      declare_parameter<double>("quality.inlier_ratio_thresh", 0.50);
    params.mean_residual_thresh_m =
      declare_parameter<double>("quality.mean_residual_thresh_m", 0.15);
    params.cov_trace_thresh = declare_parameter<double>("quality.cov_trace_thresh", 0.05);
    params.free_space_consistency_thresh =
      declare_parameter<double>("quality.free_space_consistency_thresh", 0.85);
    params.free_space_safe_dist_m =
      declare_parameter<double>("quality.free_space_safe_dist_m", 0.20);
    params.free_space_ray_step_m =
      declare_parameter<double>("quality.free_space_ray_step_m", 0.10);
    params.free_space_ray_endpoint_margin_m =
      declare_parameter<double>("quality.free_space_ray_endpoint_margin_m", 0.20);
    params.free_space_ray_safe_dist_m =
      declare_parameter<double>("quality.free_space_ray_safe_dist_m", 0.05);
    params.free_space_ray_max_rays =
      declare_parameter<int>("quality.free_space_ray_max_rays", 512);
    params.inlier_ratio_denominator =
      declare_parameter<std::string>("quality.inlier_ratio_denominator", "input_points");
    params.free_space_mode =
      declare_parameter<std::string>("quality.free_space_mode", "endpoint_distance");

    params.n_lost_frames = declare_parameter<int>("state_machine.n_lost_frames", 5);
    params.n_recover_frames = declare_parameter<int>("state_machine.n_recover_frames", 3);
    params.max_lost_seconds =
      declare_parameter<double>("state_machine.max_lost_seconds", 30.0);
    params.first_frame_grace =
      declare_parameter<bool>("state_machine.first_frame_grace", true);

    params.enable_layer1 = declare_parameter<bool>("relocalize.enable_layer1", true);
    params.layer1_xy_range_m =
      declare_parameter<double>("relocalize.layer1_xy_range_m", 0.5);
    params.layer1_yaw_range_deg =
      declare_parameter<double>("relocalize.layer1_yaw_range_deg", 15.0);
    params.enable_layer2 = declare_parameter<bool>("relocalize.enable_layer2", true);
    params.layer2_seeds = declare_parameter<int>("relocalize.layer2_seeds", 200);
    params.enable_layer3 = declare_parameter<bool>("relocalize.enable_layer3", false);

    params.imu_enable = declare_parameter<bool>("imu.enable", false);
    params.imu_topic = declare_parameter<std::string>("imu.topic", "/livox/imu");
    params.imu_buffer_seconds = declare_parameter<double>("imu.buffer_seconds", 5.0);
    params.imu_max_time_gap_s = declare_parameter<double>("imu.max_time_gap_s", 0.20);

    params.velocity_lpf_alpha =
      declare_parameter<double>("predict.velocity_lpf_alpha", 0.3);
    params.max_velocity_xy_mps =
      declare_parameter<double>("predict.max_velocity_xy_mps", 2.0);
    params.max_velocity_yaw_rad_s =
      declare_parameter<double>("predict.max_velocity_yaw_rad_s", 1.5);
    params.predict_use_imu_yaw =
      declare_parameter<bool>("predict.use_imu_yaw", false);

    params.deskew_yaw_only =
      declare_parameter<bool>("deskew.yaw_only", false);

    params.publish_mode = declare_parameter<std::string>("tf.publish_mode", "direct");
    params.parent_frame = declare_parameter<std::string>("tf.parent_frame", "map_bim");
    params.child_frame = declare_parameter<std::string>("tf.child_frame", "base_link");
    params.tf_publish_rate_hz = declare_parameter<double>("tf.publish_rate_hz", 10.0);
    params.freeze_on_lost = declare_parameter<bool>("tf.freeze_on_lost", true);

    params.status_publish_rate_hz =
      declare_parameter<double>("status.publish_rate_hz", 5.0);
    params.state_publish_rate_hz =
      declare_parameter<double>("status.state_publish_rate_hz", 1.0);

    params.odom_publish = declare_parameter<bool>("odom.publish", true);
    params.odom_topic = declare_parameter<std::string>("odom.topic", "/bim/odom");
    params.odom_publish_rate_hz =
      declare_parameter<double>("odom.publish_rate_hz", 10.0);
    params.odom_twist_covariance_xy =
      declare_parameter<double>("odom.twist_covariance_xy", 0.25);
    params.odom_twist_covariance_yaw =
      declare_parameter<double>("odom.twist_covariance_yaw", 0.25);

    params.output_write_debug_csv =
      declare_parameter<bool>("output.write_debug_csv", false);
    params.output_debug_csv_path = declare_parameter<std::string>(
      "output.debug_csv_path", "/tmp/bim_localizer_debug.csv");

    return params;
  }

  void validate_params() const
  {
    if (params_.init_source != "yaml" && params_.init_source != "topic" &&
      params_.init_source != "both")
    {
      throw std::runtime_error("init.init_source must be yaml, topic, or both");
    }
    if (params_.publish_mode != "direct") {
      throw std::runtime_error("tf.publish_mode must be direct in M3 v1");
    }
    if (!params_.load_l_map || !params_.load_g_dist || !params_.load_g_occ ||
      !params_.load_r_map)
    {
      throw std::runtime_error("M3 v1 requires load_l_map/load_g_dist/load_g_occ/load_r_map");
    }
    if (params_.load_c_map || params_.load_d_map) {
      RCLCPP_INFO(
        get_logger(), "C_map/D_map loading is disabled in M3 v1; ignoring load_c_map/load_d_map");
    }
    if (params_.enable_layer3) {
      throw std::runtime_error("relocalize.enable_layer3 must be false in M3 v1");
    }
    if ((params_.predict_use_imu_yaw || params_.deskew_yaw_only) && !params_.imu_enable) {
      throw std::runtime_error("imu.enable must be true when IMU prediction or deskew is enabled");
    }
    if (params_.imu_enable) {
      if (params_.imu_topic.empty()) {
        throw std::runtime_error("imu.topic must not be empty when imu.enable is true");
      }
      if (!(params_.imu_buffer_seconds > 0.0) || !std::isfinite(params_.imu_buffer_seconds) ||
        !(params_.imu_max_time_gap_s > 0.0) || !std::isfinite(params_.imu_max_time_gap_s))
      {
        throw std::runtime_error("imu timing parameters are invalid");
      }
    }
    if (params_.z_floor_m > params_.z_ceiling_m) {
      throw std::runtime_error("filter z range is invalid");
    }
    if (params_.z_frame != "livox" && params_.z_frame != "base_link") {
      throw std::runtime_error("filter.z_frame must be livox or base_link");
    }
    if (params_.r_min_m < 0.0 || params_.r_min_m > params_.r_max_m) {
      throw std::runtime_error("filter radius range is invalid");
    }
    if (params_.inlier_ratio_denominator != "input_points" &&
      params_.inlier_ratio_denominator != "correspondences")
    {
      throw std::runtime_error(
        "quality.inlier_ratio_denominator must be input_points or correspondences");
    }
    if (params_.free_space_mode != "endpoint_distance" &&
      params_.free_space_mode != "pose_clearance" &&
      params_.free_space_mode != "ray_clearance" &&
      params_.free_space_mode != "disabled")
    {
      throw std::runtime_error(
        "quality.free_space_mode must be endpoint_distance, pose_clearance, ray_clearance, or disabled");
    }
    if (params_.voxel_size_m <= 0.0 || params_.l_map_grid_cell_m <= 0.0 ||
      params_.max_correspondence_m <= 0.0)
    {
      throw std::runtime_error("filter/icp metric parameters must be positive");
    }
    if (params_.motion_prior_enable &&
      (!(params_.motion_prior_xy_sigma_m > 0.0) ||
      !std::isfinite(params_.motion_prior_xy_sigma_m) ||
      !(params_.motion_prior_yaw_sigma_rad > 0.0) ||
      !std::isfinite(params_.motion_prior_yaw_sigma_rad)))
    {
      throw std::runtime_error("icp motion prior sigma parameters must be positive");
    }
    if (params_.free_space_ray_step_m <= 0.0 ||
      params_.free_space_ray_endpoint_margin_m < 0.0 ||
      params_.free_space_ray_safe_dist_m < 0.0)
    {
      throw std::runtime_error("quality free-space ray metric parameters are invalid");
    }
    if (params_.odom_publish) {
      if (params_.odom_topic.empty()) {
        throw std::runtime_error("odom.topic must not be empty when odom.publish is true");
      }
      if (!(params_.odom_publish_rate_hz > 0.0) || !std::isfinite(params_.odom_publish_rate_hz) ||
        params_.odom_twist_covariance_xy < 0.0 || params_.odom_twist_covariance_yaw < 0.0)
      {
        throw std::runtime_error("odom parameters are invalid");
      }
    }
    if (params_.icp_max_iter <= 0 || params_.n_lost_frames <= 0 ||
      params_.n_recover_frames <= 0 || params_.layer2_seeds < 0 ||
      params_.free_space_ray_max_rays < 0)
    {
      throw std::runtime_error("integer parameters are invalid");
    }
  }

  void load_artifacts()
  {
    const fs::path dir(params_.bim_data_dir);
    if (!fs::is_directory(dir)) {
      throw std::runtime_error("bim_data_dir is not a directory: " + params_.bim_data_dir);
    }
    RCLCPP_INFO(get_logger(), "loading BIM artifacts from %s", params_.bim_data_dir.c_str());
    load_l_map(dir / "L_map.npz");
    load_g_dist(dir / "G_dist.npz");
    load_g_occ(dir / "G_occ.npy", dir / "G_occ_meta.json");
    load_r_map(dir / "R_map.json");
  }

  void load_l_map(const fs::path & path)
  {
    const auto archive = cnpy::npz_load(path_string(path));
    const auto & p1 = require_array(archive, "p1");
    const auto & p2 = require_array(archive, "p2");
    const auto & thickness = require_array(archive, "thickness");
    const auto & wall_angle = require_array(archive, "wall_angle");
    const auto & element_index = require_array(archive, "element_index");
    const auto & length = require_array(archive, "length");

    require_shape_2d(p1, "L_map.p1", 2, sizeof(float));
    require_shape_2d(p2, "L_map.p2", 2, sizeof(float));
    const size_t n = p1.shape[0];
    if (p2.shape[0] != n) {
      throw std::runtime_error("L_map.p2 row mismatch");
    }
    require_shape_1d(thickness, "L_map.thickness", n, sizeof(float));
    require_shape_1d(wall_angle, "L_map.wall_angle", n, sizeof(float));
    require_shape_1d(element_index, "L_map.element_index", n, sizeof(int32_t));
    require_shape_1d(length, "L_map.length", n, sizeof(float));

    const auto * p1_data = p1.data<float>();
    const auto * p2_data = p2.data<float>();
    wall_segments_.clear();
    wall_lines_.clear();
    wall_segments_.reserve(n);
    wall_lines_.reserve(n);
    for (size_t i = 0U; i < n; ++i) {
      const Eigen::Vector2d a(p1_data[i * 2U + 0U], p1_data[i * 2U + 1U]);
      const Eigen::Vector2d b(p2_data[i * 2U + 0U], p2_data[i * 2U + 1U]);
      const Eigen::Vector2d d = b - a;
      const double len = d.norm();
      if (len <= std::numeric_limits<double>::epsilon()) {
        continue;
      }
      wall_segments_.emplace_back(a.x(), a.y(), b.x(), b.y());
      LineSegment line;
      line.p1 = a;
      line.p2 = b;
      line.length = len;
      line.normal = Eigen::Vector2d(-d.y(), d.x()) / len;
      wall_lines_.push_back(line);
    }
    if (wall_lines_.empty()) {
      throw std::runtime_error("L_map contains no valid wall segments");
    }
    RCLCPP_INFO(get_logger(), "loaded L_map: num_walls=%zu", wall_lines_.size());
  }

  void load_g_dist(const fs::path & path)
  {
    const auto archive = cnpy::npz_load(path_string(path));
    const auto & dist = require_array(archive, "dist_m");
    const auto & origin_arr = require_array(archive, "origin");
    const auto & resolution_arr = require_array(archive, "resolution");
    require_rank(dist, "G_dist.dist_m", 2);
    require_word_size(dist, "G_dist.dist_m", sizeof(float));
    require_shape_1d(origin_arr, "G_dist.origin", 2, sizeof(float));

    g_dist_.height = dist.shape[0];
    g_dist_.width = dist.shape[1];
    g_dist_.origin =
      Eigen::Vector2d(origin_arr.data<float>()[0], origin_arr.data<float>()[1]);
    g_dist_.resolution = scalar_float(resolution_arr, "G_dist.resolution");
    g_dist_.values.resize(static_cast<int>(g_dist_.height), static_cast<int>(g_dist_.width));
    std::copy(
      dist.data<float>(), dist.data<float>() + g_dist_.height * g_dist_.width,
      g_dist_.values.data());

    const auto shape_iter = archive.find("shape");
    if (shape_iter != archive.end()) {
      const auto & shape_arr = shape_iter->second;
      require_shape_1d(shape_arr, "G_dist.shape", 2, sizeof(int32_t));
      const auto * shape_data = shape_arr.data<int32_t>();
      if (shape_data[0] != static_cast<int32_t>(g_dist_.height) ||
        shape_data[1] != static_cast<int32_t>(g_dist_.width))
      {
        throw std::runtime_error("G_dist.shape does not match dist_m");
      }
    }

    double max_dist = 0.0;
    for (int row = 0; row < g_dist_.values.rows(); ++row) {
      for (int col = 0; col < g_dist_.values.cols(); ++col) {
        const float value = g_dist_.values(row, col);
        if (std::isfinite(value)) {
          max_dist = std::max(max_dist, static_cast<double>(value));
        }
      }
    }
    RCLCPP_INFO(
      get_logger(), "loaded G_dist: width=%zu height=%zu resolution=%.3f max_dist=%.3f",
      g_dist_.width, g_dist_.height, g_dist_.resolution, max_dist);
  }

  void load_g_occ(const fs::path & npy_path, const fs::path & meta_path)
  {
    const auto grid = cnpy::npy_load(path_string(npy_path));
    require_rank(grid, "G_occ", 2);
    require_word_size(grid, "G_occ", sizeof(uint8_t));
    const auto meta = load_json(meta_path);
    if (!meta.contains("resolution") || !meta.contains("origin") || !meta.contains("shape")) {
      throw std::runtime_error("G_occ_meta missing required keys");
    }
    const auto shape = meta.at("shape").get<std::vector<size_t>>();
    const auto origin = meta.at("origin").get<std::vector<double>>();
    if (shape.size() != 2U || origin.size() != 2U) {
      throw std::runtime_error("G_occ_meta shape/origin size mismatch");
    }
    g_occ_.height = grid.shape[0];
    g_occ_.width = grid.shape[1];
    if (shape[0] != g_occ_.height || shape[1] != g_occ_.width) {
      throw std::runtime_error("G_occ_meta shape does not match G_occ.npy");
    }
    g_occ_.origin = Eigen::Vector2d(origin[0], origin[1]);
    g_occ_.resolution = meta.at("resolution").get<double>();
    g_occ_.values.resize(static_cast<int>(g_occ_.height), static_cast<int>(g_occ_.width));
    std::copy(
      grid.data<uint8_t>(), grid.data<uint8_t>() + g_occ_.height * g_occ_.width,
      g_occ_.values.data());

    size_t free_count = 0U;
    size_t occupied_count = 0U;
    size_t unknown_count = 0U;
    for (int row = 0; row < g_occ_.values.rows(); ++row) {
      for (int col = 0; col < g_occ_.values.cols(); ++col) {
        const uint8_t value = g_occ_.values(row, col);
        if (value == 0U) {
          ++free_count;
        } else if (value == 1U) {
          ++occupied_count;
        } else {
          ++unknown_count;
        }
      }
    }
    RCLCPP_INFO(
      get_logger(),
      "loaded G_occ: width=%zu height=%zu free=%zu occupied=%zu unknown=%zu",
      g_occ_.width, g_occ_.height, free_count, occupied_count, unknown_count);
  }

  void load_r_map(const fs::path & path)
  {
    const auto value = load_json(path);
    if (!value.contains("rooms") || !value.at("rooms").is_array() ||
      !value.contains("doors") || !value.at("doors").is_array())
    {
      throw std::runtime_error("R_map.json must contain rooms[] and doors[]");
    }

    rooms_.clear();
    for (const auto & room_json : value.at("rooms")) {
      if (!room_json.contains("id") || !room_json.contains("polygon_xy")) {
        throw std::runtime_error("R_map room missing id or polygon_xy");
      }
      Room room;
      room.id = room_json.at("id").get<int>();
      for (const auto & xy : room_json.at("polygon_xy")) {
        if (!xy.is_array() || xy.size() != 2U) {
          throw std::runtime_error("R_map polygon point must be [x, y]");
        }
        room.polygon.emplace_back(xy.at(0).get<double>(), xy.at(1).get<double>());
      }
      rooms_.push_back(room);
    }
    RCLCPP_INFO(
      get_logger(), "loaded R_map: rooms=%zu doors=%zu", rooms_.size(),
      value.at("doors").size());
  }

  void build_l_map_grid()
  {
    line_grid_.clear();
    size_t refs = 0U;
    for (size_t i = 0U; i < wall_lines_.size(); ++i) {
      const auto cells =
        cells_for_segment(wall_lines_[i].p1, wall_lines_[i].p2, params_.l_map_grid_cell_m);
      for (const auto & cell : cells) {
        auto & bucket = line_grid_[pack_cell_key(cell.first, cell.second)];
        if (std::find(bucket.begin(), bucket.end(), static_cast<int>(i)) == bucket.end()) {
          bucket.push_back(static_cast<int>(i));
          ++refs;
        }
      }
    }
    avg_lines_per_cell_ = line_grid_.empty() ? 0.0 :
      static_cast<double>(refs) / static_cast<double>(line_grid_.size());
    RCLCPP_INFO(
      get_logger(),
      "built L_map grid index: cell_m=%.3f cells=%zu line_refs=%zu avg_lines_per_cell=%.3f",
      params_.l_map_grid_cell_m, line_grid_.size(), refs, avg_lines_per_cell_);
  }

  void wait_for_static_transform()
  {
    const auto start = std::chrono::steady_clock::now();
    const auto deadline = start + std::chrono::seconds(2);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      try {
        const auto transform = tf_buffer_->lookupTransform(
          params_.child_frame, kLidarFrame, tf2::TimePointZero, tf2::durationFromSec(0.05));
        base_from_livox_ = tf2::transformToEigen(transform);
        have_base_from_livox_ = true;
        RCLCPP_INFO(
          get_logger(), "cached static transform %s <- %s",
          transform.header.frame_id.c_str(), transform.child_frame_id.c_str());
        return;
      } catch (const tf2::TransformException &) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
    }
    throw std::runtime_error("missing required static transform base_link <- livox_frame");
  }

  void create_ros_interfaces()
  {
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/livox/lidar", rclcpp::QoS(rclcpp::KeepLast(2)).best_effort(),
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        handle_cloud(msg);
      });

    if (params_.imu_enable) {
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        params_.imu_topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
          handle_imu(msg);
        });
    }

    if (params_.init_source == "topic" || params_.init_source == "both") {
      init_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        params_.initial_pose_topic, rclcpp::QoS(1).reliable().transient_local(),
        [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
          handle_init_pose(msg);
        });
    }

    status_pub_ = create_publisher<LocalizationStatusMsg>(
      "/bim/localization_status", rclcpp::QoS(10).reliable());
    state_pub_ = create_publisher<StateInfoMsg>(
      "/bim/m3_state", rclcpp::QoS(1).reliable().transient_local());
    if (params_.odom_publish) {
      odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
        params_.odom_topic, rclcpp::QoS(20).reliable());
    }

    tf_timer_ = create_wall_timer(
      period_from_hz(params_.tf_publish_rate_hz, "tf.publish_rate_hz"),
      [this]() { publish_tf(); });
    status_timer_ = create_wall_timer(
      period_from_hz(params_.status_publish_rate_hz, "status.publish_rate_hz"),
      [this]() { publish_status(); });
    state_timer_ = create_wall_timer(
      period_from_hz(params_.state_publish_rate_hz, "status.state_publish_rate_hz"),
      [this]() { publish_state(); });
    if (params_.odom_publish) {
      odom_timer_ = create_wall_timer(
        period_from_hz(params_.odom_publish_rate_hz, "odom.publish_rate_hz"),
        [this]() { publish_odometry(); });
    }
  }

  void initialize_state_from_params()
  {
    velocity_ = Eigen::Vector3d::Zero();
    if (params_.init_source == "yaml" || params_.init_source == "both") {
      last_pose_ = params_.initial_pose;
      last_valid_pose_ = params_.initial_pose;
      have_pose_ = true;
      first_frame_grace_remaining_ = params_.first_frame_grace;
      last_status_code_ = LocalizationStatusMsg::STATUS_SUCCESS;
      last_quality_.failed_count = 0;
      last_quality_.success = true;
      last_quality_.confidence = 1.0;
      transition_to(StateInfoMsg::STATE_TRACKING, "yaml initial_pose");
    } else {
      transition_to(StateInfoMsg::STATE_WAITING_INIT, "waiting for init_pose topic");
    }
    publish_state();
  }

  void transition_to(uint8_t new_state, const std::string & reason)
  {
    if (state_ == new_state) {
      return;
    }
    const uint8_t old_state = state_;
    state_ = new_state;
    last_transition_time_ = now();
    RCLCPP_INFO(
      get_logger(), "state_machine entered %s from %s: %s",
      state_name(state_).c_str(), state_name(old_state).c_str(), reason.c_str());
    if (new_state == StateInfoMsg::STATE_LOST) {
      lost_since_ = last_transition_time_;
      recover_count_ = 0;
    }
    publish_state();
  }

  void handle_imu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    if (!params_.imu_enable) {
      return;
    }
    const rclcpp::Time stamp = msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0 ?
      now() : rclcpp::Time(msg->header.stamp);
    const Eigen::Vector3d angular_livox(
      msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
    if (!angular_livox.allFinite()) {
      return;
    }

    const Eigen::Vector3d angular_base = base_from_livox_.linear() * angular_livox;
    const double yaw_rate = angular_base.z();
    if (!std::isfinite(yaw_rate)) {
      return;
    }

    if (!imu_samples_.empty()) {
      const double dt = (stamp - imu_samples_.back().stamp).seconds();
      if (!(dt > 0.0) || !std::isfinite(dt)) {
        return;
      }
      ImuSample sample;
      sample.stamp = stamp;
      sample.yaw_rate_rad_s = yaw_rate;
      sample.yaw_rad =
        imu_samples_.back().yaw_rad +
        0.5 * (imu_samples_.back().yaw_rate_rad_s + yaw_rate) * dt;
      imu_samples_.push_back(sample);
    } else {
      imu_samples_.push_back(ImuSample{stamp, yaw_rate, 0.0});
    }
    prune_imu_buffer(stamp);
  }

  void handle_init_pose(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    Pose2D pose;
    pose.x = msg->pose.pose.position.x;
    pose.y = msg->pose.pose.position.y;
    pose.yaw = normalize_angle(yaw_from_quaternion(msg->pose.pose.orientation));
    last_pose_ = pose;
    last_valid_pose_ = pose;
    have_pose_ = true;
    velocity_ = Eigen::Vector3d::Zero();
    last_update_stamp_.reset();
    lost_count_ = 0;
    recover_count_ = 0;
    first_frame_grace_remaining_ = params_.first_frame_grace;
    last_status_code_ = LocalizationStatusMsg::STATUS_SUCCESS;
    last_failure_reason_.clear();
    transition_to(StateInfoMsg::STATE_TRACKING, "init_pose topic");
  }

  void handle_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (state_ == StateInfoMsg::STATE_WAITING_INIT || !have_pose_) {
      return;
    }
    const rclcpp::Time stamp = msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0 ?
      now() : rclcpp::Time(msg->header.stamp);
    const auto points = preprocess_cloud(*msg, stamp);
    if (points.empty()) {
      handle_tracking_failure("empty_cloud");
      write_debug_csv_row(stamp, status_pose(), effective_status(), last_failure_reason_,
        last_quality_, 0U, 0U, 0);
      return;
    }

    if (state_ == StateInfoMsg::STATE_LOST) {
      handle_lost_frame(points);
      write_debug_csv_row(stamp, status_pose(), effective_status(), last_failure_reason_,
        last_quality_, points.size(), last_icp_correspondences_, 0);
      return;
    }

    const Pose2D predicted = predict_pose(stamp);
    IcpResult icp = run_icp(points, predicted, params_.icp_max_iter);
    QualityMetric quality = evaluate_quality(icp, points);

    if (icp.success && !motion_is_plausible(icp.pose, stamp)) {
      quality.success = false;
      quality.failed_count = std::max(quality.failed_count, 1);
      quality.failure_reason = quality.failure_reason.empty() ?
        "velocity_limit" : quality.failure_reason + ";velocity_limit";
    }

    last_quality_ = quality;
    last_icp_correspondences_ = icp.correspondences;

    if (quality.success) {
      last_covariance_ = icp.covariance;
      update_pose_and_velocity(icp.pose, stamp);
      last_valid_pose_ = last_pose_;
      lost_count_ = 0;
      last_status_code_ = LocalizationStatusMsg::STATUS_SUCCESS;
      last_failure_reason_.clear();
      first_frame_grace_remaining_ = false;
      write_debug_csv_row(stamp, status_pose(), effective_status(), last_failure_reason_,
        last_quality_, points.size(), icp.correspondences, icp.iterations);
      return;
    }

    last_status_code_ = LocalizationStatusMsg::STATUS_AMBIGUOUS;
    last_failure_reason_ = quality.failure_reason;
    if (first_frame_grace_remaining_) {
      first_frame_grace_remaining_ = false;
      lost_count_ = 0;
      RCLCPP_INFO(
        get_logger(), "first frame grace consumed: %s", quality.failure_reason.c_str());
      write_debug_csv_row(stamp, status_pose(), effective_status(), last_failure_reason_,
        last_quality_, points.size(), icp.correspondences, icp.iterations);
      return;
    }

    ++lost_count_;
    if (lost_count_ >= params_.n_lost_frames) {
      last_status_code_ = LocalizationStatusMsg::STATUS_FAILURE;
      transition_to(StateInfoMsg::STATE_LOST, quality.failure_reason);
    }
    write_debug_csv_row(stamp, status_pose(), effective_status(), last_failure_reason_,
      last_quality_, points.size(), icp.correspondences, icp.iterations);
  }

  void prune_imu_buffer(const rclcpp::Time & latest_stamp)
  {
    while (!imu_samples_.empty()) {
      const double age = (latest_stamp - imu_samples_.front().stamp).seconds();
      if (age <= params_.imu_buffer_seconds || !std::isfinite(age)) {
        break;
      }
      imu_samples_.pop_front();
    }
  }

  std::optional<double> imu_yaw_at(const rclcpp::Time & stamp) const
  {
    if (imu_samples_.empty()) {
      return std::nullopt;
    }

    const int64_t target_ns = stamp.nanoseconds();
    const auto after = std::lower_bound(
      imu_samples_.begin(), imu_samples_.end(), target_ns,
      [](const ImuSample & sample, int64_t ns) {
        return sample.stamp.nanoseconds() < ns;
      });

    if (after == imu_samples_.begin()) {
      const double gap = (after->stamp - stamp).seconds();
      if (std::abs(gap) > params_.imu_max_time_gap_s || !std::isfinite(gap)) {
        return std::nullopt;
      }
      return after->yaw_rad - after->yaw_rate_rad_s * gap;
    }

    if (after == imu_samples_.end()) {
      const auto & last = imu_samples_.back();
      const double gap = (stamp - last.stamp).seconds();
      if (std::abs(gap) > params_.imu_max_time_gap_s || !std::isfinite(gap)) {
        return std::nullopt;
      }
      return last.yaw_rad + last.yaw_rate_rad_s * gap;
    }

    if (after->stamp.nanoseconds() == target_ns) {
      return after->yaw_rad;
    }

    const auto before = std::prev(after);
    const double dt = (after->stamp - before->stamp).seconds();
    const double offset = (stamp - before->stamp).seconds();
    if (!(dt > 0.0) || !std::isfinite(dt) || !std::isfinite(offset) ||
      dt > params_.imu_max_time_gap_s)
    {
      return std::nullopt;
    }
    const double ratio = std::clamp(offset / dt, 0.0, 1.0);
    return before->yaw_rad + ratio * (after->yaw_rad - before->yaw_rad);
  }

  std::optional<double> imu_yaw_delta(
    const rclcpp::Time & from_stamp, const rclcpp::Time & to_stamp) const
  {
    const auto from_yaw = imu_yaw_at(from_stamp);
    const auto to_yaw = imu_yaw_at(to_stamp);
    if (!from_yaw.has_value() || !to_yaw.has_value()) {
      return std::nullopt;
    }
    return *to_yaw - *from_yaw;
  }

  std::optional<rclcpp::Time> point_timestamp(
    const sensor_msgs::msg::PointCloud2 & msg, size_t point_offset,
    const PointFieldLayout & layout, const rclcpp::Time & reference_stamp) const
  {
    int64_t stamp_ns = 0;
    if (layout.timestamp_datatype == sensor_msgs::msg::PointField::FLOAT64) {
      const auto value = read_point_field<double>(msg, point_offset, layout.timestamp_offset);
      if (!value.has_value() || !std::isfinite(*value)) {
        return std::nullopt;
      }
      if (std::abs(*value) > 1.0e12) {
        stamp_ns = static_cast<int64_t>(std::llround(*value));
      } else if (std::abs(*value) < 10.0) {
        stamp_ns = reference_stamp.nanoseconds() +
          static_cast<int64_t>(std::llround(*value * 1.0e9));
      } else {
        stamp_ns = static_cast<int64_t>(std::llround(*value * 1.0e9));
      }
    } else if (layout.timestamp_datatype == sensor_msgs::msg::PointField::FLOAT32) {
      const auto value = read_point_field<float>(msg, point_offset, layout.timestamp_offset);
      if (!value.has_value() || !std::isfinite(*value)) {
        return std::nullopt;
      }
      if (std::abs(*value) < 10.0F) {
        stamp_ns = reference_stamp.nanoseconds() +
          static_cast<int64_t>(std::llround(static_cast<double>(*value) * 1.0e9));
      } else {
        stamp_ns = static_cast<int64_t>(std::llround(static_cast<double>(*value) * 1.0e9));
      }
    } else {
      return std::nullopt;
    }
    return rclcpp::Time(stamp_ns, RCL_ROS_TIME);
  }

  std::optional<std::vector<Eigen::Vector2d>> preprocess_cloud_yaw_deskew(
    const sensor_msgs::msg::PointCloud2 & msg, const rclcpp::Time & reference_stamp) const
  {
    if (!params_.deskew_yaw_only || !params_.imu_enable || msg.is_bigendian) {
      return std::nullopt;
    }
    const auto layout = point_field_layout(msg);
    if (!layout.has_value()) {
      return std::nullopt;
    }
    const auto reference_yaw = imu_yaw_at(reference_stamp);
    if (!reference_yaw.has_value()) {
      return std::nullopt;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr deskewed(new pcl::PointCloud<pcl::PointXYZ>());
    deskewed->reserve(static_cast<size_t>(msg.width) * static_cast<size_t>(msg.height));
    for (uint32_t row = 0U; row < msg.height; ++row) {
      for (uint32_t col = 0U; col < msg.width; ++col) {
        const size_t point_offset =
          static_cast<size_t>(row) * msg.row_step + static_cast<size_t>(col) * msg.point_step;
        const auto x = read_point_field<float>(msg, point_offset, layout->x_offset);
        const auto y = read_point_field<float>(msg, point_offset, layout->y_offset);
        const auto z = read_point_field<float>(msg, point_offset, layout->z_offset);
        if (!x.has_value() || !y.has_value() || !z.has_value()) {
          return std::nullopt;
        }
        if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {
          continue;
        }

        const Eigen::Vector3d p_livox(*x, *y, *z);
        const Eigen::Vector3d p_base = base_from_livox_ * p_livox;
        const double z_for_filter = params_.z_frame == "base_link" ?
          p_base.z() : static_cast<double>(*z);
        if (z_for_filter < params_.z_floor_m || z_for_filter > params_.z_ceiling_m) {
          continue;
        }
        const double r = std::hypot(static_cast<double>(*x), static_cast<double>(*y));
        if (r < params_.r_min_m || r > params_.r_max_m) {
          continue;
        }

        const auto point_stamp = point_timestamp(msg, point_offset, *layout, reference_stamp);
        if (!point_stamp.has_value()) {
          return std::nullopt;
        }
        const auto point_yaw = imu_yaw_at(*point_stamp);
        if (!point_yaw.has_value()) {
          return std::nullopt;
        }
        const double yaw_delta = *point_yaw - *reference_yaw;
        const Eigen::Vector2d xy = rotate2d(Eigen::Vector2d(p_base.x(), p_base.y()), yaw_delta);
        deskewed->push_back(pcl::PointXYZ(
            static_cast<float>(xy.x()), static_cast<float>(xy.y()), static_cast<float>(p_base.z())));
      }
    }
    if (deskewed->empty()) {
      return std::vector<Eigen::Vector2d>{};
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(deskewed);
    const auto leaf = static_cast<float>(params_.voxel_size_m);
    voxel.setLeafSize(leaf, leaf, leaf);
    voxel.filter(*downsampled);

    std::vector<Eigen::Vector2d> points;
    points.reserve(downsampled->size());
    for (const auto & point : downsampled->points) {
      points.emplace_back(point.x, point.y);
    }
    return points;
  }

  std::vector<Eigen::Vector2d> preprocess_cloud_without_deskew(
    const sensor_msgs::msg::PointCloud2 & msg) const
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(msg, *raw);

    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>());
    filtered->reserve(raw->size());
    for (const auto & point : raw->points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      const Eigen::Vector3d p_livox(point.x, point.y, point.z);
      const double z_for_filter = params_.z_frame == "base_link" ?
        (base_from_livox_ * p_livox).z() : static_cast<double>(point.z);
      if (z_for_filter < params_.z_floor_m || z_for_filter > params_.z_ceiling_m) {
        continue;
      }
      const double r = std::hypot(static_cast<double>(point.x), static_cast<double>(point.y));
      if (r < params_.r_min_m || r > params_.r_max_m) {
        continue;
      }
      filtered->push_back(point);
    }
    if (filtered->empty()) {
      return {};
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(filtered);
    const auto leaf = static_cast<float>(params_.voxel_size_m);
    voxel.setLeafSize(leaf, leaf, leaf);
    voxel.filter(*downsampled);

    std::vector<Eigen::Vector2d> points;
    points.reserve(downsampled->size());
    for (const auto & point : downsampled->points) {
      const Eigen::Vector3d p_livox(point.x, point.y, point.z);
      const Eigen::Vector3d p_base = base_from_livox_ * p_livox;
      points.emplace_back(p_base.x(), p_base.y());
    }
    return points;
  }

  std::vector<Eigen::Vector2d> preprocess_cloud(
    const sensor_msgs::msg::PointCloud2 & msg, const rclcpp::Time & reference_stamp) const
  {
    const auto deskewed = preprocess_cloud_yaw_deskew(msg, reference_stamp);
    if (deskewed.has_value()) {
      return *deskewed;
    }
    return preprocess_cloud_without_deskew(msg);
  }

  Pose2D predict_pose(const rclcpp::Time & stamp) const
  {
    Pose2D predicted = last_pose_;
    if (!last_update_stamp_.has_value()) {
      return predicted;
    }
    const double dt = (stamp - *last_update_stamp_).seconds();
    if (!(dt > 0.0) || !std::isfinite(dt)) {
      return predicted;
    }
    predicted.x += velocity_.x() * dt;
    predicted.y += velocity_.y() * dt;
    const auto imu_delta_yaw = params_.predict_use_imu_yaw ?
      imu_yaw_delta(*last_update_stamp_, stamp) : std::optional<double>{};
    predicted.yaw = normalize_angle(
      predicted.yaw + (imu_delta_yaw.has_value() ? *imu_delta_yaw : velocity_.z() * dt));
    return predicted;
  }

  bool nearest_line(
    const Eigen::Vector2d & point, int * best_index, double * best_signed_distance) const
  {
    const int ix = grid_index(point.x(), params_.l_map_grid_cell_m);
    const int iy = grid_index(point.y(), params_.l_map_grid_cell_m);
    std::vector<int> candidates;
    candidates.reserve(32U);
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        const auto iter = line_grid_.find(pack_cell_key(ix + dx, iy + dy));
        if (iter == line_grid_.end()) {
          continue;
        }
        candidates.insert(candidates.end(), iter->second.begin(), iter->second.end());
      }
    }
    if (candidates.empty()) {
      return false;
    }
    std::sort(candidates.begin(), candidates.end());
    candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());

    double best_abs = std::numeric_limits<double>::infinity();
    int selected = -1;
    double selected_signed = 0.0;
    for (const int index : candidates) {
      const auto & line = wall_lines_[static_cast<size_t>(index)];
      const double signed_distance = line.normal.dot(point - line.p1);
      const double abs_distance = std::abs(signed_distance);
      if (abs_distance < best_abs) {
        best_abs = abs_distance;
        selected = index;
        selected_signed = signed_distance;
      }
    }
    if (selected < 0 || best_abs > params_.max_correspondence_m) {
      return false;
    }
    *best_index = selected;
    *best_signed_distance = selected_signed;
    return true;
  }

  void add_motion_prior(IcpStats * stats, const Pose2D & pose, const Pose2D & prior) const
  {
    const double xy_sigma = params_.motion_prior_xy_sigma_m;
    const double yaw_sigma = params_.motion_prior_yaw_sigma_rad;
    if (!(xy_sigma > 0.0) || !(yaw_sigma > 0.0) ||
      !std::isfinite(xy_sigma) || !std::isfinite(yaw_sigma))
    {
      return;
    }
    const double xy_weight = 1.0 / (xy_sigma * xy_sigma);
    const double yaw_weight = 1.0 / (yaw_sigma * yaw_sigma);
    const Eigen::Vector3d residual(
      pose.x - prior.x,
      pose.y - prior.y,
      angle_delta(pose.yaw, prior.yaw));

    stats->hessian(0, 0) += xy_weight;
    stats->hessian(1, 1) += xy_weight;
    stats->hessian(2, 2) += yaw_weight;
    stats->gradient.x() += xy_weight * residual.x();
    stats->gradient.y() += xy_weight * residual.y();
    stats->gradient.z() += yaw_weight * residual.z();
  }

  IcpStats build_icp_system(
    const std::vector<Eigen::Vector2d> & points, const Pose2D & pose,
    const std::optional<Pose2D> & prior_pose = std::nullopt) const
  {
    IcpStats stats;
    stats.abs_residuals.reserve(points.size());
    for (const auto & p_lidar : points) {
      const Eigen::Vector2d p_map = transform_point(pose, p_lidar);
      int line_index = -1;
      double residual = 0.0;
      if (!nearest_line(p_map, &line_index, &residual)) {
        continue;
      }
      const auto & line = wall_lines_[static_cast<size_t>(line_index)];
      const Eigen::Vector2d yaw_term = rotate2d(p_lidar, pose.yaw + kPi * 0.5);
      Eigen::RowVector3d jacobian;
      jacobian << line.normal.x(), line.normal.y(), line.normal.dot(yaw_term);
      stats.hessian.noalias() += jacobian.transpose() * jacobian;
      stats.gradient.noalias() += jacobian.transpose() * residual;
      stats.sum_sq_residual += residual * residual;
      stats.abs_residuals.push_back(std::abs(residual));
      ++stats.correspondences;
    }
    if (params_.motion_prior_enable && prior_pose.has_value()) {
      add_motion_prior(&stats, pose, *prior_pose);
    }
    if (stats.correspondences > 0U) {
      double sum = 0.0;
      for (const double residual : stats.abs_residuals) {
        sum += residual;
      }
      stats.mean_abs_residual = sum / static_cast<double>(stats.correspondences);
    }
    return stats;
  }

  // TODO: 将来抽 bim_icp_core lib, 与 Phase 5 verifier 共用 (m2_verifier.md §4.4)
  IcpResult run_icp(
    const std::vector<Eigen::Vector2d> & points, const Pose2D & initial_pose,
    int max_iter) const
  {
    IcpResult result;
    result.pose = initial_pose;
    result.input_points = points.size();

    Pose2D pose = initial_pose;
    double previous_mean = std::numeric_limits<double>::infinity();
    const std::optional<Pose2D> prior_pose =
      params_.motion_prior_enable ? std::optional<Pose2D>(initial_pose) : std::nullopt;
    for (int iter = 0; iter < max_iter; ++iter) {
      IcpStats stats = build_icp_system(points, pose, prior_pose);
      if (stats.correspondences < kMinIcpCorrespondences) {
        result.pose = pose;
        result.correspondences = stats.correspondences;
        result.failure_reason = "icp_too_few_correspondences";
        return result;
      }

      Eigen::LDLT<Eigen::Matrix3d> ldlt(stats.hessian);
      if (ldlt.info() != Eigen::Success) {
        result.pose = pose;
        result.correspondences = stats.correspondences;
        result.failure_reason = "icp_singular";
        return result;
      }
      const Eigen::Vector3d delta = ldlt.solve(-stats.gradient);
      if (!delta.allFinite()) {
        result.pose = pose;
        result.correspondences = stats.correspondences;
        result.failure_reason = "icp_nonfinite_delta";
        return result;
      }

      pose.x += delta.x();
      pose.y += delta.y();
      pose.yaw = normalize_angle(pose.yaw + delta.z());
      result.iterations = iter + 1;

      const bool delta_converged =
        std::hypot(delta.x(), delta.y()) < params_.convergence_xy_m &&
        std::abs(delta.z()) < params_.convergence_yaw_rad;
      const bool residual_converged =
        std::isfinite(previous_mean) &&
        std::abs(previous_mean - stats.mean_abs_residual) <=
        std::max(1.0e-12, std::abs(previous_mean) * 0.01);
      previous_mean = stats.mean_abs_residual;
      if (delta_converged || residual_converged) {
        break;
      }
    }

    IcpStats final_stats = build_icp_system(points, pose);
    result.pose = pose;
    result.correspondences = final_stats.correspondences;
    result.mean_abs_residual = final_stats.mean_abs_residual;
    result.abs_residuals = std::move(final_stats.abs_residuals);
    if (final_stats.correspondences < kMinIcpCorrespondences) {
      result.failure_reason = "icp_too_few_correspondences";
      return result;
    }

    Eigen::LDLT<Eigen::Matrix3d> ldlt(final_stats.hessian);
    if (ldlt.info() != Eigen::Success) {
      result.failure_reason = "icp_singular";
      return result;
    }
    const double dof = std::max<double>(
      1.0, static_cast<double>(final_stats.correspondences) - 3.0);
    const double sigma2 = final_stats.sum_sq_residual / dof;
    result.covariance = ldlt.solve(Eigen::Matrix3d::Identity()) * sigma2;
    if (!result.covariance.allFinite()) {
      result.covariance = Eigen::Matrix3d::Identity() * kLargeCovariance;
    }
    result.success = true;
    return result;
  }

  double pose_clearance_consistency(const Pose2D & pose) const
  {
    const auto distance = g_dist_.value_at(pose.x, pose.y);
    return distance.has_value() && std::isfinite(*distance) &&
      *distance > params_.free_space_safe_dist_m ? 1.0 : 0.0;
  }

  double endpoint_distance_consistency(
    const Pose2D & pose, const std::vector<Eigen::Vector2d> & points) const
  {
    if (points.empty()) {
      return 0.0;
    }
    size_t free_points = 0U;
    for (const auto & point : points) {
      const Eigen::Vector2d world = transform_point(pose, point);
      const auto distance = g_dist_.value_at(world.x(), world.y());
      if (distance.has_value() && std::isfinite(*distance) &&
        *distance > params_.free_space_safe_dist_m)
      {
        ++free_points;
      }
    }
    return static_cast<double>(free_points) / static_cast<double>(points.size());
  }

  bool ray_sample_is_free(const Eigen::Vector2d & world) const
  {
    if (!g_occ_.is_free(world.x(), world.y())) {
      return false;
    }
    const auto distance = g_dist_.value_at(world.x(), world.y());
    return distance.has_value() && std::isfinite(*distance) &&
      *distance > params_.free_space_ray_safe_dist_m;
  }

  double ray_free_space_consistency(
    const Pose2D & pose, const std::vector<Eigen::Vector2d> & points) const
  {
    if (points.empty()) {
      return 0.0;
    }

    const Eigen::Vector2d sensor_base(
      base_from_livox_.translation().x(), base_from_livox_.translation().y());
    const int max_rays = params_.free_space_ray_max_rays;
    const size_t stride =
      max_rays > 0 && points.size() > static_cast<size_t>(max_rays) ?
      static_cast<size_t>(std::ceil(
        static_cast<double>(points.size()) / static_cast<double>(max_rays))) : 1U;

    size_t checked_samples = 0U;
    size_t consistent_samples = 0U;
    for (size_t index = 0U; index < points.size(); index += stride) {
      const Eigen::Vector2d ray_base = points[index] - sensor_base;
      const double range = ray_base.norm();
      const double checked_length = range - params_.free_space_ray_endpoint_margin_m;
      if (!(checked_length > 0.0) || !std::isfinite(checked_length) ||
        !(range > std::numeric_limits<double>::epsilon()))
      {
        continue;
      }

      const int samples = std::max(
        1, static_cast<int>(std::ceil(checked_length / params_.free_space_ray_step_m)));
      for (int sample = 1; sample <= samples; ++sample) {
        const double along = std::min(
          checked_length, static_cast<double>(sample) * params_.free_space_ray_step_m);
        const Eigen::Vector2d sample_base = sensor_base + ray_base * (along / range);
        const Eigen::Vector2d sample_world = transform_point(pose, sample_base);
        ++checked_samples;
        if (ray_sample_is_free(sample_world)) {
          ++consistent_samples;
        }
      }
    }
    return checked_samples > 0U ?
      static_cast<double>(consistent_samples) / static_cast<double>(checked_samples) : 0.0;
  }

  QualityMetric evaluate_quality(
    const IcpResult & icp, const std::vector<Eigen::Vector2d> & points) const
  {
    QualityMetric quality;
    if (!icp.success || points.empty()) {
      quality.failure_reason = icp.failure_reason.empty() ? "icp_failed" : icp.failure_reason;
      return quality;
    }

    size_t inliers = 0U;
    double inlier_sum = 0.0;
    for (const double residual : icp.abs_residuals) {
      if (residual < params_.inlier_dist_m) {
        ++inliers;
        inlier_sum += residual;
      }
    }
    const size_t inlier_denominator = params_.inlier_ratio_denominator == "correspondences" ?
      icp.abs_residuals.size() : points.size();
    quality.inlier_ratio =
      inlier_denominator > 0U ?
      static_cast<double>(inliers) / static_cast<double>(inlier_denominator) : 0.0;
    quality.mean_residual_m = inliers > 0U ?
      inlier_sum / static_cast<double>(inliers) : std::numeric_limits<double>::infinity();
    quality.cov_trace = icp.covariance(0, 0) + icp.covariance(1, 1) + icp.covariance(2, 2);

    if (params_.free_space_mode == "disabled") {
      quality.free_space_consistency = 1.0;
    } else if (params_.free_space_mode == "pose_clearance") {
      quality.free_space_consistency = pose_clearance_consistency(icp.pose);
    } else if (params_.free_space_mode == "ray_clearance") {
      quality.free_space_consistency = std::min(
        pose_clearance_consistency(icp.pose), ray_free_space_consistency(icp.pose, points));
    } else {
      quality.free_space_consistency = endpoint_distance_consistency(icp.pose, points);
    }

    std::vector<std::string> failures;
    if (quality.inlier_ratio <= params_.inlier_ratio_thresh) {
      failures.emplace_back("inlier_ratio");
    }
    if (!(quality.mean_residual_m < params_.mean_residual_thresh_m)) {
      failures.emplace_back("mean_residual");
    }
    if (!(quality.cov_trace < params_.cov_trace_thresh)) {
      failures.emplace_back("cov_trace");
    }
    if (quality.free_space_consistency <= params_.free_space_consistency_thresh) {
      failures.emplace_back("free_space_consistency");
    }
    quality.failed_count = static_cast<int>(failures.size());
    quality.success = failures.empty();
    if (!failures.empty()) {
      quality.failure_reason = failures.front();
      for (size_t i = 1U; i < failures.size(); ++i) {
        quality.failure_reason += ";";
        quality.failure_reason += failures[i];
      }
    }
    const double residual_for_confidence =
      std::isfinite(quality.mean_residual_m) ? quality.mean_residual_m : 1.0;
    quality.confidence = std::clamp(
      quality.inlier_ratio * std::exp(-residual_for_confidence / 0.10), 0.0, 1.0);
    return quality;
  }

  bool motion_is_plausible(const Pose2D & pose, const rclcpp::Time & stamp) const
  {
    if (!last_update_stamp_.has_value()) {
      return true;
    }
    const double dt = (stamp - *last_update_stamp_).seconds();
    if (!(dt > 0.0) || !std::isfinite(dt)) {
      return true;
    }
    const double speed = std::hypot(pose.x - last_pose_.x, pose.y - last_pose_.y) / dt;
    const double yaw_rate = std::abs(angle_delta(pose.yaw, last_pose_.yaw)) / dt;
    return speed <= params_.max_velocity_xy_mps &&
      yaw_rate <= params_.max_velocity_yaw_rad_s;
  }

  void update_pose_and_velocity(const Pose2D & pose, const rclcpp::Time & stamp)
  {
    if (last_update_stamp_.has_value()) {
      const double dt = (stamp - *last_update_stamp_).seconds();
      if (dt > 0.0 && std::isfinite(dt)) {
        const Eigen::Vector3d measured(
          (pose.x - last_pose_.x) / dt,
          (pose.y - last_pose_.y) / dt,
          angle_delta(pose.yaw, last_pose_.yaw) / dt);
        const double alpha = std::clamp(params_.velocity_lpf_alpha, 0.0, 1.0);
        velocity_ = alpha * measured + (1.0 - alpha) * velocity_;
      }
    }
    last_pose_ = pose;
    last_update_stamp_ = stamp;
  }

  void handle_tracking_failure(const std::string & reason)
  {
    last_status_code_ = LocalizationStatusMsg::STATUS_AMBIGUOUS;
    last_failure_reason_ = reason;
    last_quality_.success = false;
    last_quality_.failed_count = 4;
    last_quality_.failure_reason = reason;
    last_quality_.confidence = 0.0;
    last_icp_correspondences_ = 0U;
    if (first_frame_grace_remaining_) {
      first_frame_grace_remaining_ = false;
      lost_count_ = 0;
      return;
    }
    ++lost_count_;
    if (lost_count_ >= params_.n_lost_frames) {
      last_status_code_ = LocalizationStatusMsg::STATUS_FAILURE;
      transition_to(StateInfoMsg::STATE_LOST, reason);
    }
  }

  void handle_lost_frame(const std::vector<Eigen::Vector2d> & points)
  {
    last_status_code_ = LocalizationStatusMsg::STATUS_FAILURE;
    last_failure_reason_ = "lost";
    const auto elapsed_lost = (now() - lost_since_).seconds();
    if (elapsed_lost > params_.max_lost_seconds) {
      last_failure_reason_ = "lost_timeout";
      return;
    }

    std::optional<std::pair<Pose2D, QualityMetric>> candidate = relocalize(points);
    if (!candidate.has_value()) {
      recover_count_ = 0;
      return;
    }

    recovery_pose_ = candidate->first;
    last_quality_ = candidate->second;
    ++recover_count_;
    if (recover_count_ >= params_.n_recover_frames) {
      last_pose_ = *recovery_pose_;
      last_valid_pose_ = last_pose_;
      velocity_ = Eigen::Vector3d::Zero();
      last_update_stamp_.reset();
      lost_count_ = 0;
      last_status_code_ = LocalizationStatusMsg::STATUS_SUCCESS;
      last_failure_reason_.clear();
      recovery_pose_.reset();
      transition_to(StateInfoMsg::STATE_TRACKING, "relocalize_success");
    }
  }

  std::optional<std::pair<Pose2D, QualityMetric>> relocalize(
    const std::vector<Eigen::Vector2d> & points) const
  {
    std::optional<std::pair<Pose2D, QualityMetric>> best;
    if (params_.enable_layer1) {
      best = relocalize_layer1(points);
      if (best.has_value() && best->second.success) {
        return best;
      }
    }
    if (params_.enable_layer2) {
      const auto layer2 = relocalize_layer2(points);
      if (layer2.has_value() && layer2->second.success) {
        return layer2;
      }
      if (!best.has_value()) {
        best = layer2;
      }
    }
    return best && best->second.success ? best : std::nullopt;
  }

  std::optional<std::pair<Pose2D, QualityMetric>> relocalize_layer1(
    const std::vector<Eigen::Vector2d> & points) const
  {
    std::optional<std::pair<Pose2D, QualityMetric>> best;
    const Pose2D center = recovery_pose_.value_or(last_pose_);
    const std::array<double, 3> offsets = {
      -params_.layer1_xy_range_m, 0.0, params_.layer1_xy_range_m};
    const double yaw_range = params_.layer1_yaw_range_deg * kPi / 180.0;
    const std::array<double, 5> yaw_offsets = {
      -yaw_range, -0.5 * yaw_range, 0.0, 0.5 * yaw_range, yaw_range};
    for (const double dx : offsets) {
      for (const double dy : offsets) {
        for (const double dyaw : yaw_offsets) {
          Pose2D seed{center.x + dx, center.y + dy, normalize_angle(center.yaw + dyaw)};
          IcpResult icp = run_icp(points, seed, std::min(params_.icp_max_iter, 5));
          QualityMetric quality = evaluate_quality(icp, points);
          if (!icp.success) {
            continue;
          }
          if (!best.has_value() || quality.confidence > best->second.confidence) {
            best = std::make_pair(icp.pose, quality);
          }
          if (quality.success) {
            return best;
          }
        }
      }
    }
    return best && best->second.success ? best : std::nullopt;
  }

  std::optional<std::pair<Pose2D, QualityMetric>> relocalize_layer2(
    const std::vector<Eigen::Vector2d> & points) const
  {
    const Room * room = current_room(last_pose_);
    if (room == nullptr) {
      return std::nullopt;
    }
    Eigen::Vector2d min_xy(
      std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity());
    Eigen::Vector2d max_xy(
      -std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity());
    for (const auto & point : room->polygon) {
      min_xy = min_xy.cwiseMin(point);
      max_xy = max_xy.cwiseMax(point);
    }

    std::mt19937 rng(12345U);
    std::uniform_real_distribution<double> x_dist(min_xy.x(), max_xy.x());
    std::uniform_real_distribution<double> y_dist(min_xy.y(), max_xy.y());
    std::uniform_int_distribution<int> yaw_bin_dist(0, 11);

    std::vector<std::pair<Pose2D, QualityMetric>> coarse;
    coarse.reserve(static_cast<size_t>(params_.layer2_seeds));
    int accepted = 0;
    const int max_attempts = std::max(1, params_.layer2_seeds * 20);
    for (int attempt = 0; attempt < max_attempts && accepted < params_.layer2_seeds; ++attempt) {
      const Eigen::Vector2d xy(x_dist(rng), y_dist(rng));
      if (!point_in_polygon(xy, room->polygon) || !g_occ_.is_free(xy.x(), xy.y())) {
        continue;
      }
      ++accepted;
      Pose2D seed{xy.x(), xy.y(), normalize_angle(yaw_bin_dist(rng) * kPi / 6.0)};
      IcpResult icp = run_icp(points, seed, std::min(params_.icp_max_iter, 3));
      QualityMetric quality = evaluate_quality(icp, points);
      if (icp.success) {
        coarse.emplace_back(icp.pose, quality);
      }
    }

    if (coarse.empty()) {
      return std::nullopt;
    }
    std::sort(
      coarse.begin(), coarse.end(),
      [](const auto & a, const auto & b) {
        return a.second.confidence > b.second.confidence;
      });
    const size_t top_count = std::min<size_t>(10U, coarse.size());
    std::optional<std::pair<Pose2D, QualityMetric>> best;
    for (size_t i = 0U; i < top_count; ++i) {
      IcpResult icp = run_icp(points, coarse[i].first, params_.icp_max_iter);
      QualityMetric quality = evaluate_quality(icp, points);
      if (!icp.success) {
        continue;
      }
      if (!best.has_value() || quality.confidence > best->second.confidence) {
        best = std::make_pair(icp.pose, quality);
      }
      if (quality.success) {
        return best;
      }
    }
    return best && best->second.success ? best : std::nullopt;
  }

  const Room * current_room(const Pose2D & pose) const
  {
    const Eigen::Vector2d point(pose.x, pose.y);
    for (const auto & room : rooms_) {
      if (point_in_polygon(point, room.polygon)) {
        return &room;
      }
    }
    return nullptr;
  }

  void publish_tf()
  {
    if (state_ != StateInfoMsg::STATE_TRACKING || !have_pose_) {
      if (state_ == StateInfoMsg::STATE_LOST && !params_.freeze_on_lost) {
        publish_tf_pose(last_valid_pose_);
      }
      return;
    }
    publish_tf_pose(last_pose_);
  }

  void publish_tf_pose(const Pose2D & pose)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = now();
    transform.header.frame_id = params_.parent_frame;
    transform.child_frame_id = params_.child_frame;
    transform.transform.translation.x = pose.x;
    transform.transform.translation.y = pose.y;
    transform.transform.translation.z = 0.0;
    transform.transform.rotation = quaternion_from_yaw(pose.yaw);
    tf_broadcaster_->sendTransform(transform);
  }

  void publish_status()
  {
    if (state_ == StateInfoMsg::STATE_WAITING_INIT || !have_pose_) {
      return;
    }
    LocalizationStatusMsg msg;
    msg.header.stamp = now();
    msg.header.frame_id = params_.parent_frame;
    msg.status = state_ == StateInfoMsg::STATE_LOST ?
      LocalizationStatusMsg::STATUS_FAILURE : last_status_code_;
    msg.failure_reason = msg.status == LocalizationStatusMsg::STATUS_SUCCESS ?
      "" : last_failure_reason_;
    const Pose2D & pose = state_ == StateInfoMsg::STATE_LOST ? last_valid_pose_ : last_pose_;
    fill_pose_with_covariance(pose, last_covariance_, &msg.best_pose);
    msg.confidence = static_cast<float>(last_quality_.confidence);
    msg.num_candidates_passed = static_cast<uint32_t>(std::min<size_t>(
      last_icp_correspondences_, std::numeric_limits<uint32_t>::max()));
    status_pub_->publish(msg);
  }

  void publish_odometry()
  {
    if (!odom_pub_ || state_ == StateInfoMsg::STATE_WAITING_INIT || !have_pose_) {
      return;
    }
    if (state_ == StateInfoMsg::STATE_LOST && params_.freeze_on_lost) {
      return;
    }

    const bool tracking = state_ == StateInfoMsg::STATE_TRACKING;
    const Pose2D & pose = tracking ? last_pose_ : last_valid_pose_;
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = now();
    msg.header.frame_id = params_.parent_frame;
    msg.child_frame_id = params_.child_frame;
    fill_pose_with_covariance(pose, last_covariance_, &msg.pose);

    const Eigen::Vector3d velocity_map = tracking ? velocity_ : Eigen::Vector3d::Zero();
    const Eigen::Vector2d linear_base =
      rotate2d(Eigen::Vector2d(velocity_map.x(), velocity_map.y()), -pose.yaw);
    msg.twist.twist.linear.x = linear_base.x();
    msg.twist.twist.linear.y = linear_base.y();
    msg.twist.twist.linear.z = 0.0;
    msg.twist.twist.angular.x = 0.0;
    msg.twist.twist.angular.y = 0.0;
    msg.twist.twist.angular.z = velocity_map.z();
    fill_twist_covariance(&msg.twist);
    odom_pub_->publish(msg);
  }

  uint8_t effective_status() const
  {
    return state_ == StateInfoMsg::STATE_LOST ?
      LocalizationStatusMsg::STATUS_FAILURE : last_status_code_;
  }

  const Pose2D & status_pose() const
  {
    return state_ == StateInfoMsg::STATE_LOST ? last_valid_pose_ : last_pose_;
  }

  void open_debug_csv()
  {
    if (!params_.output_write_debug_csv) {
      return;
    }
    if (params_.output_debug_csv_path.empty()) {
      throw std::runtime_error("output.debug_csv_path must not be empty when CSV output is enabled");
    }
    const fs::path csv_path(params_.output_debug_csv_path);
    if (csv_path.has_parent_path()) {
      fs::create_directories(csv_path.parent_path());
    }
    debug_csv_.open(csv_path, std::ios::out | std::ios::trunc);
    if (!debug_csv_) {
      throw std::runtime_error("failed to open debug CSV: " + csv_path.string());
    }
    debug_csv_ <<
      "stamp_sec,x,y,yaw_rad,status,status_code,confidence,num_correspondences,"
      "num_candidates_passed,failure_reason,inlier_ratio,mean_residual_m,cov_trace,"
      "free_space_consistency,input_points,icp_iterations\n";
    RCLCPP_INFO(get_logger(), "writing M3 debug CSV to %s", csv_path.string().c_str());
  }

  void write_debug_csv_row(
    const rclcpp::Time & stamp, const Pose2D & pose, uint8_t status,
    const std::string & failure_reason, const QualityMetric & quality, size_t input_points,
    size_t correspondences, int iterations)
  {
    if (!debug_csv_) {
      return;
    }
    debug_csv_ << std::fixed << std::setprecision(9)
      << static_cast<double>(stamp.nanoseconds()) * 1.0e-9 << ','
      << pose.x << ','
      << pose.y << ','
      << pose.yaw << ','
      << status_name(status) << ','
      << static_cast<int>(status) << ','
      << quality.confidence << ','
      << correspondences << ','
      << correspondences << ','
      << failure_reason << ','
      << quality.inlier_ratio << ','
      << quality.mean_residual_m << ','
      << quality.cov_trace << ','
      << quality.free_space_consistency << ','
      << input_points << ','
      << iterations << '\n';
    debug_csv_.flush();
  }

  void fill_pose_with_covariance(
    const Pose2D & pose, const Eigen::Matrix3d & covariance,
    geometry_msgs::msg::PoseWithCovariance * output) const
  {
    output->pose.position.x = pose.x;
    output->pose.position.y = pose.y;
    output->pose.position.z = 0.0;
    output->pose.orientation = quaternion_from_yaw(pose.yaw);
    output->covariance.fill(0.0);
    output->covariance[0] = covariance(0, 0);
    output->covariance[1] = covariance(0, 1);
    output->covariance[5] = covariance(0, 2);
    output->covariance[6] = covariance(1, 0);
    output->covariance[7] = covariance(1, 1);
    output->covariance[11] = covariance(1, 2);
    output->covariance[30] = covariance(2, 0);
    output->covariance[31] = covariance(2, 1);
    output->covariance[35] = covariance(2, 2);
    output->covariance[14] = kLargeCovariance;
    output->covariance[21] = kLargeCovariance;
    output->covariance[28] = kLargeCovariance;
  }

  void fill_twist_covariance(geometry_msgs::msg::TwistWithCovariance * output) const
  {
    output->covariance.fill(0.0);
    output->covariance[0] = params_.odom_twist_covariance_xy;
    output->covariance[7] = params_.odom_twist_covariance_xy;
    output->covariance[14] = kLargeCovariance;
    output->covariance[21] = kLargeCovariance;
    output->covariance[28] = kLargeCovariance;
    output->covariance[35] = params_.odom_twist_covariance_yaw;
  }

  void publish_state()
  {
    if (!state_pub_) {
      return;
    }
    StateInfoMsg msg;
    const rclcpp::Time stamp = now();
    msg.header.stamp = stamp;
    msg.header.frame_id = params_.parent_frame;
    msg.state = state_;
    const int64_t uptime_ns = (stamp - start_time_).nanoseconds();
    msg.uptime.sec = static_cast<int32_t>(uptime_ns / 1000000000LL);
    msg.uptime.nanosec = static_cast<uint32_t>(uptime_ns % 1000000000LL);
    const int64_t transition_ns = last_transition_time_.nanoseconds();
    msg.last_transition_time.sec = static_cast<int32_t>(transition_ns / 1000000000LL);
    msg.last_transition_time.nanosec =
      static_cast<uint32_t>(transition_ns % 1000000000LL);
    msg.current_state_name = state_name(state_);
    msg.tracking_confidence = static_cast<float>(last_quality_.confidence);
    state_pub_->publish(msg);
  }

  Params params_;
  rclcpp::Time start_time_;
  rclcpp::Time last_transition_time_;
  uint8_t state_{StateInfoMsg::STATE_WAITING_INIT};

  std::vector<Eigen::Vector4f> wall_segments_;
  std::vector<LineSegment> wall_lines_;
  FloatGrid g_dist_;
  OccGrid g_occ_;
  std::vector<Room> rooms_;
  std::unordered_map<int64_t, std::vector<int>> line_grid_;
  double avg_lines_per_cell_{0.0};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  Eigen::Isometry3d base_from_livox_{Eigen::Isometry3d::Identity()};
  bool have_base_from_livox_{false};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pose_sub_;
  rclcpp::Publisher<LocalizationStatusMsg>::SharedPtr status_pub_;
  rclcpp::Publisher<StateInfoMsg>::SharedPtr state_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp::TimerBase::SharedPtr odom_timer_;

  Pose2D last_pose_;
  Pose2D last_valid_pose_;
  std::optional<Pose2D> recovery_pose_;
  bool have_pose_{false};
  std::optional<rclcpp::Time> last_update_stamp_;
  Eigen::Vector3d velocity_{Eigen::Vector3d::Zero()};
  std::deque<ImuSample> imu_samples_;
  bool first_frame_grace_remaining_{false};
  int lost_count_{0};
  int recover_count_{0};
  rclcpp::Time lost_since_{0, 0, RCL_ROS_TIME};

  QualityMetric last_quality_;
  Eigen::Matrix3d last_covariance_{Eigen::Matrix3d::Zero()};
  uint8_t last_status_code_{LocalizationStatusMsg::STATUS_FAILURE};
  std::string last_failure_reason_;
  size_t last_icp_correspondences_{0U};
  std::ofstream debug_csv_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<BimLocalizerNode>());
  } catch (const std::exception & err) {
    RCLCPP_FATAL(rclcpp::get_logger("bim_localizer"), "%s", err.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
