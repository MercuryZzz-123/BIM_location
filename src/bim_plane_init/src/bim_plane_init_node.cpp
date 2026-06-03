#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <pcl/ModelCoefficients.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/sac_segmentation.h>

#include "bim_msgs/msg/localization_status.hpp"
#include "cnpy.h"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nlohmann/json.hpp"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace fs = std::filesystem;
using json = nlohmann::json;
using LocalizationStatusMsg = bim_msgs::msg::LocalizationStatus;

namespace
{
constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kLargeCovariance = 1.0e6;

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
  std::string bim_data_dir;
  std::string map_frame{"map_bim"};
  std::string base_frame{"base_link"};
  std::string lidar_frame{"livox_frame"};

  double accumulation_duration_s{20.0};

  double z_min_m{0.20};
  double z_max_m{2.50};
  double r_min_m{0.5};
  double r_max_m{12.0};
  double voxel_size_m{0.08};

  double fallback_roll_rad{0.0};
  double fallback_pitch_rad{0.5139946};
  double fallback_yaw_rad{0.0};
  double fallback_x_m{0.12057};
  double fallback_y_m{0.02329};
  double fallback_z_m{0.30881};

  double ransac_distance_threshold_m{0.05};
  int ransac_max_iterations{300};
  int ransac_min_inliers{300};
  int ransac_max_planes{8};
  double vertical_abs_nz_max{0.20};
  double merge_angle_deg{5.0};
  double merge_offset_m{0.12};

  bool use_m_sem_wall_refinement{false};
  int m_sem_refine_min_points{200};
  double m_sem_refine_max_angle_deg{15.0};

  double min_pair_angle_deg{20.0};
  double max_normal_angle_deg{10.0};
  int max_geometric_candidates{500};

  int validation_max_points{20000};
  double wall_inlier_dist_m{0.18};
  double wall_inlier_ratio_thresh{0.35};
  double mean_residual_thresh_m{0.18};
  int top_icp_candidates{30};

  int icp_max_iter{10};
  double max_correspondence_m{0.50};
  double convergence_xy_m{1.0e-4};
  double convergence_yaw_rad{1.0e-4};
  double l_map_grid_cell_m{0.50};
  int min_icp_correspondences{50};

  bool write_candidates{true};
  std::string output_dir{"/home/zyj/bim_ws/outputs123/plane_init/latest"};
  int output_max_candidates{50};
  bool write_debug_cloud{true};
  int output_max_debug_points{50000};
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

  std::optional<uint8_t> value_at(double x, double y) const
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

  bool is_non_occupied(double x, double y) const
  {
    const auto value = value_at(x, y);
    return value.has_value() && *value != 1U;
  }
};

struct LineSegment
{
  Eigen::Vector2d p1{0.0, 0.0};
  Eigen::Vector2d p2{0.0, 0.0};
  Eigen::Vector2d normal{0.0, 1.0};
  double length{0.0};
};

struct BIMPlane
{
  Eigen::Vector2d normal{0.0, 1.0};
  double offset{0.0};
  Eigen::Vector2d p1{0.0, 0.0};
  Eigen::Vector2d p2{0.0, 0.0};
  int element_index{-1};
  double length{0.0};
};

struct ScanPlane
{
  Eigen::Vector2d normal{0.0, 1.0};
  double offset{0.0};
  size_t inliers{0U};
  Eigen::Vector2d p1{0.0, 0.0};
  Eigen::Vector2d p2{0.0, 0.0};
  std::vector<Eigen::Vector3d> points;
};

struct SemWallAccumulator
{
  size_t count{0U};
  Eigen::Vector2d mean{0.0, 0.0};
  Eigen::Matrix2d m2{Eigen::Matrix2d::Zero()};

  void add(const Eigen::Vector2d & point)
  {
    ++count;
    const Eigen::Vector2d delta = point - mean;
    mean += delta / static_cast<double>(count);
    const Eigen::Vector2d delta2 = point - mean;
    m2.noalias() += delta * delta2.transpose();
  }
};

struct DistanceQuality
{
  double wall_inlier_ratio{0.0};
  double mean_residual{std::numeric_limits<double>::infinity()};
  double confidence{0.0};
  size_t sampled_points{0U};
  size_t inliers{0U};

  bool passes(double ratio_thresh, double residual_thresh) const
  {
    return wall_inlier_ratio >= ratio_thresh && mean_residual <= residual_thresh;
  }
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
  size_t correspondences{0U};
  int iterations{0};
  double mean_abs_residual{std::numeric_limits<double>::infinity()};
  std::string failure_reason;
};

struct Candidate
{
  Pose2D pose;
  std::array<int, 3> bim_indices{{-1, -1, -1}};
  std::array<int, 3> signs{{1, 1, 1}};
  double geometric_score{std::numeric_limits<double>::infinity()};
  double normal_error_rad{std::numeric_limits<double>::infinity()};
  double line_error_m{std::numeric_limits<double>::infinity()};
  DistanceQuality quality;
  bool icp_success{false};
  std::string failure_reason;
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

double deg_to_rad(double deg)
{
  return deg * kPi / 180.0;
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

geometry_msgs::msg::Quaternion quaternion_from_yaw(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw * 0.5);
  q.w = std::cos(yaw * 0.5);
  return q;
}

double line_angle_between(const Eigen::Vector2d & a, const Eigen::Vector2d & b)
{
  return std::acos(std::clamp(std::abs(a.normalized().dot(b.normalized())), -1.0, 1.0));
}

double oriented_angle_between(const Eigen::Vector2d & a, const Eigen::Vector2d & b)
{
  return std::acos(std::clamp(a.normalized().dot(b.normalized()), -1.0, 1.0));
}

void canonicalize_line(Eigen::Vector2d & normal, double & offset)
{
  const double norm = normal.norm();
  if (norm <= std::numeric_limits<double>::epsilon()) {
    return;
  }
  normal /= norm;
  if (offset < 0.0 ||
    (std::abs(offset) < 1.0e-12 &&
    (normal.x() < 0.0 || (std::abs(normal.x()) < 1.0e-12 && normal.y() < 0.0))))
  {
    normal = -normal;
    offset = -offset;
  }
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

geometry_msgs::msg::Point make_point(double x, double y, double z)
{
  geometry_msgs::msg::Point point;
  point.x = x;
  point.y = y;
  point.z = z;
  return point;
}

}  // namespace

class BimPlaneInitNode : public rclcpp::Node
{
public:
  BimPlaneInitNode()
  : rclcpp::Node("bim_plane_init"), start_time_(now())
  {
    params_ = load_params();
    validate_params();
    fallback_base_from_lidar_ = make_fallback_extrinsic();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, true);

    accumulated_cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>());
    load_artifacts();
    build_l_map_grid();
    create_ros_interfaces();

    RCLCPP_INFO(
      get_logger(),
      "bim_plane_init ready; accumulating %.1fs from /livox/lidar, output=/bim/plane_init_pose",
      params_.accumulation_duration_s);
  }

private:
  Params load_params()
  {
    Params params;
    params.bim_data_dir = declare_parameter<std::string>(
      "data.bim_data_dir", "/home/zyj/bim_ws/bim_offline/output");
    params.map_frame = declare_parameter<std::string>("frames.map_frame", "map_bim");
    params.base_frame = declare_parameter<std::string>("frames.base_frame", "base_link");
    params.lidar_frame = declare_parameter<std::string>("frames.lidar_frame", "livox_frame");

    params.accumulation_duration_s =
      declare_parameter<double>("accumulation.duration_s", 20.0);

    params.z_min_m = declare_parameter<double>("filter.z_min_m", 0.20);
    params.z_max_m = declare_parameter<double>("filter.z_max_m", 2.50);
    params.r_min_m = declare_parameter<double>("filter.r_min_m", 0.5);
    params.r_max_m = declare_parameter<double>("filter.r_max_m", 12.0);
    params.voxel_size_m = declare_parameter<double>("filter.voxel_size_m", 0.08);

    params.fallback_roll_rad = declare_parameter<double>("extrinsic.fallback_roll_rad", 0.0);
    params.fallback_pitch_rad =
      declare_parameter<double>("extrinsic.fallback_pitch_rad", 0.5139946);
    params.fallback_yaw_rad = declare_parameter<double>("extrinsic.fallback_yaw_rad", 0.0);
    params.fallback_x_m = declare_parameter<double>("extrinsic.fallback_x_m", 0.12057);
    params.fallback_y_m = declare_parameter<double>("extrinsic.fallback_y_m", 0.02329);
    params.fallback_z_m = declare_parameter<double>("extrinsic.fallback_z_m", 0.30881);

    params.ransac_distance_threshold_m =
      declare_parameter<double>("ransac.distance_threshold_m", 0.05);
    params.ransac_max_iterations = declare_parameter<int>("ransac.max_iterations", 300);
    params.ransac_min_inliers = declare_parameter<int>("ransac.min_inliers", 300);
    params.ransac_max_planes = declare_parameter<int>("ransac.max_planes", 8);
    params.vertical_abs_nz_max =
      declare_parameter<double>("ransac.vertical_abs_nz_max", 0.20);
    params.merge_angle_deg = declare_parameter<double>("ransac.merge_angle_deg", 5.0);
    params.merge_offset_m = declare_parameter<double>("ransac.merge_offset_m", 0.12);

    params.use_m_sem_wall_refinement =
      declare_parameter<bool>("bim.use_m_sem_wall_refinement", false);
    params.m_sem_refine_min_points =
      declare_parameter<int>("bim.m_sem_refine_min_points", 200);
    params.m_sem_refine_max_angle_deg =
      declare_parameter<double>("bim.m_sem_refine_max_angle_deg", 15.0);

    params.min_pair_angle_deg =
      declare_parameter<double>("matching.min_pair_angle_deg", 20.0);
    params.max_normal_angle_deg =
      declare_parameter<double>("matching.max_normal_angle_deg", 10.0);
    params.max_geometric_candidates =
      declare_parameter<int>("matching.max_geometric_candidates", 500);

    params.validation_max_points = declare_parameter<int>("validation.max_points", 20000);
    params.wall_inlier_dist_m =
      declare_parameter<double>("validation.wall_inlier_dist_m", 0.18);
    params.wall_inlier_ratio_thresh =
      declare_parameter<double>("validation.wall_inlier_ratio_thresh", 0.35);
    params.mean_residual_thresh_m =
      declare_parameter<double>("validation.mean_residual_thresh_m", 0.18);
    params.top_icp_candidates = declare_parameter<int>("validation.top_icp_candidates", 30);

    params.icp_max_iter = declare_parameter<int>("icp.max_iter", 10);
    params.max_correspondence_m =
      declare_parameter<double>("icp.max_correspondence_m", 0.50);
    params.convergence_xy_m = declare_parameter<double>("icp.convergence_xy_m", 1.0e-4);
    params.convergence_yaw_rad =
      declare_parameter<double>("icp.convergence_yaw_rad", 1.0e-4);
    params.l_map_grid_cell_m =
      declare_parameter<double>("icp.l_map_grid_cell_m", 0.50);
    params.min_icp_correspondences = declare_parameter<int>("icp.min_correspondences", 50);

    params.write_candidates = declare_parameter<bool>("output.write_candidates", true);
    params.output_dir = declare_parameter<std::string>(
      "output.output_dir", "/home/zyj/bim_ws/outputs123/plane_init/latest");
    params.output_max_candidates = declare_parameter<int>("output.max_candidates", 50);
    params.write_debug_cloud = declare_parameter<bool>("output.write_debug_cloud", true);
    params.output_max_debug_points = declare_parameter<int>("output.max_debug_points", 50000);
    return params;
  }

  void validate_params() const
  {
    if (!(params_.accumulation_duration_s > 0.0)) {
      throw std::runtime_error("accumulation.duration_s must be > 0");
    }
    if (params_.z_min_m > params_.z_max_m) {
      throw std::runtime_error("filter z range is invalid");
    }
    if (params_.r_min_m < 0.0 || params_.r_min_m > params_.r_max_m) {
      throw std::runtime_error("filter range is invalid");
    }
    if (params_.voxel_size_m <= 0.0 || params_.ransac_distance_threshold_m <= 0.0 ||
      params_.merge_offset_m <= 0.0 || params_.wall_inlier_dist_m <= 0.0 ||
      params_.max_correspondence_m <= 0.0 || params_.l_map_grid_cell_m <= 0.0)
    {
      throw std::runtime_error("metric parameters must be positive");
    }
    if (params_.ransac_min_inliers <= 0 || params_.ransac_max_planes < 3 ||
      params_.ransac_max_iterations <= 0 || params_.max_geometric_candidates <= 0 ||
      params_.top_icp_candidates <= 0 || params_.icp_max_iter <= 0 ||
      params_.min_icp_correspondences <= 0 || params_.validation_max_points <= 0 ||
      params_.output_max_candidates <= 0 || params_.output_max_debug_points <= 0)
    {
      throw std::runtime_error("integer parameters are invalid");
    }
  }

  Eigen::Isometry3d make_fallback_extrinsic() const
  {
    const Eigen::AngleAxisd roll(params_.fallback_roll_rad, Eigen::Vector3d::UnitX());
    const Eigen::AngleAxisd pitch(params_.fallback_pitch_rad, Eigen::Vector3d::UnitY());
    const Eigen::AngleAxisd yaw(params_.fallback_yaw_rad, Eigen::Vector3d::UnitZ());
    Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
    tf.linear() = (yaw * pitch * roll).toRotationMatrix();
    tf.translation() =
      Eigen::Vector3d(params_.fallback_x_m, params_.fallback_y_m, params_.fallback_z_m);
    return tf;
  }

  void create_ros_interfaces()
  {
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/bim/plane_init_pose", rclcpp::QoS(1).reliable().transient_local());
    status_pub_ = create_publisher<LocalizationStatusMsg>(
      "/bim/plane_init_status", rclcpp::QoS(1).reliable().transient_local());
    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/bim/plane_init_markers", rclcpp::QoS(1).reliable().transient_local());

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/livox/lidar", rclcpp::QoS(rclcpp::KeepLast(5)).best_effort(),
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        handle_cloud(msg);
      });

    timer_ = create_wall_timer(
      std::chrono::milliseconds(200),
      [this]() {
        maybe_finish_accumulation();
      });
  }

  void load_artifacts()
  {
    const fs::path dir(params_.bim_data_dir);
    if (!fs::is_directory(dir)) {
      throw std::runtime_error("bim_data_dir is not a directory: " + params_.bim_data_dir);
    }
    RCLCPP_INFO(get_logger(), "loading BIM artifacts from %s", params_.bim_data_dir.c_str());
    load_m_sem(dir / "M_sem.npz");
    load_l_map(dir / "L_map.npz");
    load_g_occ(dir / "G_occ.npy", dir / "G_occ_meta.json");
    load_g_dist(dir / "G_dist.npz");
  }

  void load_m_sem(const fs::path & path)
  {
    const auto archive = cnpy::npz_load(path_string(path));
    const auto & xyz = require_array(archive, "xyz");
    const auto & normals = require_array(archive, "normals");
    const auto & labels = require_array(archive, "label");
    const auto & stability = require_array(archive, "stability_id");
    const auto & element_index = require_array(archive, "element_index");

    require_shape_2d(xyz, "M_sem.xyz", 3, sizeof(float));
    const size_t n = xyz.shape[0];
    require_shape_2d(normals, "M_sem.normals", 3, sizeof(float));
    if (normals.shape[0] != n) {
      throw std::runtime_error("M_sem.normals row mismatch");
    }
    require_rank(labels, "M_sem.label", 1);
    if (labels.shape[0] != n) {
      throw std::runtime_error("M_sem.label length mismatch");
    }
    require_shape_1d(stability, "M_sem.stability_id", n, sizeof(uint8_t));
    require_shape_1d(element_index, "M_sem.element_index", n, sizeof(int32_t));

    const auto * xyz_data = xyz.data<float>();
    const auto * element_data = element_index.data<int32_t>();
    sem_by_element_.clear();
    size_t finite_points = 0U;
    for (size_t i = 0U; i < n; ++i) {
      const float x = xyz_data[i * 3U + 0U];
      const float y = xyz_data[i * 3U + 1U];
      if (!std::isfinite(x) || !std::isfinite(y)) {
        continue;
      }
      sem_by_element_[element_data[i]].add(Eigen::Vector2d(x, y));
      ++finite_points;
    }
    RCLCPP_INFO(
      get_logger(), "loaded M_sem: points=%zu finite_xy_points=%zu elements=%zu",
      n, finite_points, sem_by_element_.size());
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
    const auto * element_data = element_index.data<int32_t>();
    const auto * length_data = length.data<float>();
    bim_planes_.clear();
    wall_lines_.clear();
    bim_planes_.reserve(n);
    wall_lines_.reserve(n);

    for (size_t i = 0U; i < n; ++i) {
      const Eigen::Vector2d a(p1_data[i * 2U + 0U], p1_data[i * 2U + 1U]);
      const Eigen::Vector2d b(p2_data[i * 2U + 0U], p2_data[i * 2U + 1U]);
      const Eigen::Vector2d delta = b - a;
      const double len = delta.norm();
      if (len <= std::numeric_limits<double>::epsilon()) {
        continue;
      }

      Eigen::Vector2d normal(-delta.y(), delta.x());
      double offset = normal.normalized().dot(0.5 * (a + b));
      canonicalize_line(normal, offset);

      LineSegment line;
      line.p1 = a;
      line.p2 = b;
      line.normal = normal;
      line.length = len;
      wall_lines_.push_back(line);

      BIMPlane plane;
      plane.normal = normal;
      plane.offset = offset;
      plane.p1 = a;
      plane.p2 = b;
      plane.element_index = element_data[i];
      plane.length = std::isfinite(length_data[i]) && length_data[i] > 0.0 ? length_data[i] : len;

      maybe_refine_bim_plane_from_m_sem(&plane);
      bim_planes_.push_back(plane);
    }

    if (bim_planes_.empty() || wall_lines_.empty()) {
      throw std::runtime_error("L_map contains no valid wall segments");
    }
    RCLCPP_INFO(get_logger(), "loaded L_map: num_walls=%zu", bim_planes_.size());
  }

  void maybe_refine_bim_plane_from_m_sem(BIMPlane * plane) const
  {
    if (!params_.use_m_sem_wall_refinement) {
      return;
    }
    const auto iter = sem_by_element_.find(plane->element_index);
    if (iter == sem_by_element_.end() ||
      iter->second.count < static_cast<size_t>(params_.m_sem_refine_min_points))
    {
      return;
    }
    const auto & acc = iter->second;
    const Eigen::Matrix2d cov = acc.m2 / std::max<double>(1.0, acc.count - 1.0);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(cov);
    if (solver.info() != Eigen::Success) {
      return;
    }
    Eigen::Vector2d normal = solver.eigenvectors().col(0);
    double offset = normal.dot(acc.mean);
    if (normal.dot(plane->normal) < 0.0) {
      normal = -normal;
      offset = -offset;
    }
    canonicalize_line(normal, offset);
    if (line_angle_between(normal, plane->normal) <=
      deg_to_rad(params_.m_sem_refine_max_angle_deg))
    {
      plane->normal = normal;
      plane->offset = offset;
    }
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
    RCLCPP_INFO(
      get_logger(), "loaded G_occ: width=%zu height=%zu resolution=%.3f",
      g_occ_.width, g_occ_.height, g_occ_.resolution);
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
    RCLCPP_INFO(
      get_logger(), "loaded G_dist: width=%zu height=%zu resolution=%.3f",
      g_dist_.width, g_dist_.height, g_dist_.resolution);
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
    const double avg = line_grid_.empty() ? 0.0 :
      static_cast<double>(refs) / static_cast<double>(line_grid_.size());
    RCLCPP_INFO(
      get_logger(), "built L_map grid index: cell_m=%.3f cells=%zu refs=%zu avg=%.3f",
      params_.l_map_grid_cell_m, line_grid_.size(), refs, avg);
  }

  bool lookup_base_from_cloud_frame(
    const std::string & frame_id, Eigen::Isometry3d * base_from_lidar)
  {
    const std::string source_frame = frame_id.empty() ? params_.lidar_frame : frame_id;
    try {
      const auto transform = tf_buffer_->lookupTransform(
        params_.base_frame, source_frame, tf2::TimePointZero, tf2::durationFromSec(0.01));
      *base_from_lidar = tf2::transformToEigen(transform);
      if (!logged_tf_source_) {
        RCLCPP_INFO(
          get_logger(), "using TF transform %s <- %s",
          params_.base_frame.c_str(), source_frame.c_str());
        logged_tf_source_ = true;
      }
      return true;
    } catch (const tf2::TransformException & ex) {
      if (!logged_fallback_source_) {
        RCLCPP_WARN(
          get_logger(),
          "TF %s <- %s unavailable (%s); using configured T_base_lidar fallback",
          params_.base_frame.c_str(), source_frame.c_str(), ex.what());
        logged_fallback_source_ = true;
      }
      *base_from_lidar = fallback_base_from_lidar_;
      return false;
    }
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr downsample_cloud(
    const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & input) const
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr output(new pcl::PointCloud<pcl::PointXYZ>());
    if (input->empty()) {
      return output;
    }
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(input);
    const auto leaf = static_cast<float>(params_.voxel_size_m);
    voxel.setLeafSize(leaf, leaf, leaf);
    voxel.filter(*output);
    return output;
  }

  void handle_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (processed_) {
      return;
    }

    const double elapsed = (now() - start_time_).seconds();
    if (elapsed >= params_.accumulation_duration_s) {
      maybe_finish_accumulation();
      return;
    }

    Eigen::Isometry3d base_from_lidar = Eigen::Isometry3d::Identity();
    lookup_base_from_cloud_frame(msg->header.frame_id, &base_from_lidar);

    pcl::PointCloud<pcl::PointXYZ>::Ptr raw(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(*msg, *raw);

    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>());
    filtered->reserve(raw->size());
    for (const auto & point : raw->points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      const Eigen::Vector3d p_lidar(point.x, point.y, point.z);
      const Eigen::Vector3d p_base = base_from_lidar * p_lidar;
      if (p_base.z() < params_.z_min_m || p_base.z() > params_.z_max_m) {
        continue;
      }
      const double range = std::hypot(p_base.x(), p_base.y());
      if (range < params_.r_min_m || range > params_.r_max_m) {
        continue;
      }
      filtered->push_back(
        pcl::PointXYZ(
          static_cast<float>(p_base.x()),
          static_cast<float>(p_base.y()),
          static_cast<float>(p_base.z())));
    }

    const auto downsampled = downsample_cloud(filtered);
    *accumulated_cloud_ += *downsampled;
  }

  void maybe_finish_accumulation()
  {
    if (processed_) {
      return;
    }
    const double elapsed = (now() - start_time_).seconds();
    if (elapsed < params_.accumulation_duration_s) {
      return;
    }
    processed_ = true;
    if (timer_) {
      timer_->cancel();
    }
    process_accumulated_cloud();
  }

  void process_accumulated_cloud()
  {
    RCLCPP_INFO(
      get_logger(), "accumulation finished: raw_accumulated_points=%zu",
      accumulated_cloud_->size());

    accumulated_cloud_ = downsample_cloud(accumulated_cloud_);
    validation_points_ = make_validation_points(*accumulated_cloud_);
    if (accumulated_cloud_->empty() || validation_points_.empty()) {
      publish_failure("empty_accumulated_cloud", {}, std::nullopt);
      return;
    }
    RCLCPP_INFO(
      get_logger(), "final accumulated cloud: points=%zu validation_points=%zu",
      accumulated_cloud_->size(), validation_points_.size());

    auto scan_planes = extract_scan_planes(accumulated_cloud_);
    scan_planes = merge_scan_planes(scan_planes);
    last_scan_planes_ = scan_planes;
    const auto selected = select_three_scan_planes(scan_planes);
    if (!selected.has_value()) {
      publish_failure("scan_three_planes_not_found", scan_planes, std::nullopt);
      return;
    }

    selected_scan_planes_ = *selected;
    RCLCPP_INFO(
      get_logger(), "selected scan planes: inliers=[%zu,%zu,%zu]",
      selected_scan_planes_[0].inliers,
      selected_scan_planes_[1].inliers,
      selected_scan_planes_[2].inliers);
    for (size_t i = 0U; i < selected_scan_planes_.size(); ++i) {
      const double angle_deg =
        std::atan2(selected_scan_planes_[i].normal.y(), selected_scan_planes_[i].normal.x()) *
        180.0 / kPi;
      RCLCPP_INFO(
        get_logger(), "selected scan plane %zu: normal_angle_deg=%.2f offset=%.3f inliers=%zu",
        i, angle_deg, selected_scan_planes_[i].offset, selected_scan_planes_[i].inliers);
    }

    auto candidates = generate_geometric_candidates(selected_scan_planes_);
    if (candidates.empty()) {
      publish_failure("no_geometric_candidate", selected_scan_planes_, std::nullopt);
      return;
    }

    validate_and_refine_candidates(&candidates);
    if (candidates.empty()) {
      publish_failure("no_validated_candidate", selected_scan_planes_, std::nullopt);
      return;
    }

    std::sort(
      candidates.begin(), candidates.end(),
      [](const Candidate & a, const Candidate & b) {
        return a.quality.confidence > b.quality.confidence;
      });

    const Candidate best = candidates.front();
    num_candidates_passed_ = static_cast<uint32_t>(std::count_if(
      candidates.begin(), candidates.end(),
      [this](const Candidate & candidate) {
        return candidate.quality.passes(
          params_.wall_inlier_ratio_thresh, params_.mean_residual_thresh_m);
      }));

    const bool success = best.quality.passes(
      params_.wall_inlier_ratio_thresh, params_.mean_residual_thresh_m);
    std::string reason;
    if (!success) {
      reason = "best_candidate_below_threshold";
      reason += ":wall_inlier_ratio=" + std::to_string(best.quality.wall_inlier_ratio);
      reason += ",mean_residual=" + std::to_string(best.quality.mean_residual);
    }
    write_candidate_outputs(candidates, success, reason);
    publish_result(success, reason, selected_scan_planes_, best);
  }

  std::vector<Eigen::Vector2d> make_validation_points(
    const pcl::PointCloud<pcl::PointXYZ> & cloud) const
  {
    std::vector<Eigen::Vector2d> points;
    if (cloud.empty()) {
      return points;
    }
    const size_t max_points = static_cast<size_t>(params_.validation_max_points);
    const size_t step = std::max<size_t>(1U, (cloud.size() + max_points - 1U) / max_points);
    points.reserve(std::min(max_points, cloud.size()));
    for (size_t i = 0U; i < cloud.size(); i += step) {
      const auto & point = cloud.points[i];
      points.emplace_back(point.x, point.y);
    }
    return points;
  }

  void update_scan_plane_extent(ScanPlane * plane) const
  {
    if (plane->points.empty()) {
      const Eigen::Vector2d tangent(-plane->normal.y(), plane->normal.x());
      plane->p1 = plane->normal * plane->offset - tangent;
      plane->p2 = plane->normal * plane->offset + tangent;
      return;
    }
    const Eigen::Vector2d tangent(-plane->normal.y(), plane->normal.x());
    double min_u = std::numeric_limits<double>::infinity();
    double max_u = -std::numeric_limits<double>::infinity();
    for (const auto & point3 : plane->points) {
      const Eigen::Vector2d point(point3.x(), point3.y());
      const double u = tangent.dot(point);
      min_u = std::min(min_u, u);
      max_u = std::max(max_u, u);
    }
    plane->p1 = plane->normal * plane->offset + tangent * min_u;
    plane->p2 = plane->normal * plane->offset + tangent * max_u;
  }

  std::vector<ScanPlane> extract_scan_planes(
    const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & cloud) const
  {
    std::vector<ScanPlane> planes;
    pcl::PointCloud<pcl::PointXYZ>::Ptr remaining(new pcl::PointCloud<pcl::PointXYZ>(*cloud));
    for (int i = 0; i < params_.ransac_max_planes; ++i) {
      if (remaining->size() < static_cast<size_t>(params_.ransac_min_inliers)) {
        break;
      }

      pcl::SACSegmentation<pcl::PointXYZ> seg;
      seg.setOptimizeCoefficients(true);
      seg.setModelType(pcl::SACMODEL_PLANE);
      seg.setMethodType(pcl::SAC_RANSAC);
      seg.setMaxIterations(params_.ransac_max_iterations);
      seg.setDistanceThreshold(params_.ransac_distance_threshold_m);
      seg.setInputCloud(remaining);

      pcl::PointIndices::Ptr inliers(new pcl::PointIndices());
      pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients());
      seg.segment(*inliers, *coefficients);
      if (inliers->indices.size() < static_cast<size_t>(params_.ransac_min_inliers) ||
        coefficients->values.size() < 4U)
      {
        break;
      }

      pcl::PointCloud<pcl::PointXYZ>::Ptr inlier_cloud(new pcl::PointCloud<pcl::PointXYZ>());
      pcl::ExtractIndices<pcl::PointXYZ> extract;
      extract.setInputCloud(remaining);
      extract.setIndices(inliers);
      extract.setNegative(false);
      extract.filter(*inlier_cloud);

      pcl::PointCloud<pcl::PointXYZ>::Ptr next(new pcl::PointCloud<pcl::PointXYZ>());
      extract.setNegative(true);
      extract.filter(*next);
      remaining = next;

      Eigen::Vector3d normal3(
        coefficients->values[0], coefficients->values[1], coefficients->values[2]);
      double plane_d = coefficients->values[3];
      const double norm3 = normal3.norm();
      if (norm3 <= std::numeric_limits<double>::epsilon()) {
        continue;
      }
      normal3 /= norm3;
      plane_d /= norm3;
      if (std::abs(normal3.z()) >= params_.vertical_abs_nz_max) {
        continue;
      }

      Eigen::Vector2d normal(normal3.x(), normal3.y());
      const double norm2 = normal.norm();
      if (norm2 <= std::numeric_limits<double>::epsilon()) {
        continue;
      }
      double offset = -plane_d / norm2;
      normal /= norm2;
      canonicalize_line(normal, offset);

      ScanPlane plane;
      plane.normal = normal;
      plane.offset = offset;
      plane.inliers = inlier_cloud->size();
      plane.points.reserve(inlier_cloud->size());
      for (const auto & point : inlier_cloud->points) {
        plane.points.emplace_back(point.x, point.y, point.z);
      }
      update_scan_plane_extent(&plane);
      planes.push_back(std::move(plane));
    }

    RCLCPP_INFO(get_logger(), "RANSAC extracted vertical scan planes=%zu", planes.size());
    return planes;
  }

  std::vector<ScanPlane> merge_scan_planes(std::vector<ScanPlane> planes) const
  {
    std::sort(
      planes.begin(), planes.end(),
      [](const ScanPlane & a, const ScanPlane & b) {
        return a.inliers > b.inliers;
      });

    std::vector<ScanPlane> merged;
    const double merge_angle = deg_to_rad(params_.merge_angle_deg);
    for (auto & plane : planes) {
      bool consumed = false;
      for (auto & target : merged) {
        const double sign = target.normal.dot(plane.normal) < 0.0 ? -1.0 : 1.0;
        const double angle = oriented_angle_between(sign * plane.normal, target.normal);
        const double offset_delta = std::abs(sign * plane.offset - target.offset);
        if (angle > merge_angle || offset_delta > params_.merge_offset_m) {
          continue;
        }

        const double w_target = static_cast<double>(target.inliers);
        const double w_plane = static_cast<double>(plane.inliers);
        target.normal = (w_target * target.normal + w_plane * sign * plane.normal).normalized();
        target.offset =
          (w_target * target.offset + w_plane * sign * plane.offset) / (w_target + w_plane);
        canonicalize_line(target.normal, target.offset);
        target.inliers += plane.inliers;
        target.points.insert(target.points.end(), plane.points.begin(), plane.points.end());
        update_scan_plane_extent(&target);
        consumed = true;
        break;
      }
      if (!consumed) {
        merged.push_back(std::move(plane));
      }
    }

    std::sort(
      merged.begin(), merged.end(),
      [](const ScanPlane & a, const ScanPlane & b) {
        return a.inliers > b.inliers;
      });
    RCLCPP_INFO(get_logger(), "merged scan planes=%zu", merged.size());
    return merged;
  }

  std::optional<std::vector<ScanPlane>> select_three_scan_planes(
    const std::vector<ScanPlane> & planes) const
  {
    if (planes.size() < 3U) {
      return std::nullopt;
    }
    const double min_pair_angle = deg_to_rad(params_.min_pair_angle_deg);
    std::optional<std::array<size_t, 3>> best_indices;
    size_t best_inliers = 0U;
    for (size_t i = 0U; i + 2U < planes.size(); ++i) {
      for (size_t j = i + 1U; j + 1U < planes.size(); ++j) {
        for (size_t k = j + 1U; k < planes.size(); ++k) {
          const double a01 = line_angle_between(planes[i].normal, planes[j].normal);
          const double a02 = line_angle_between(planes[i].normal, planes[k].normal);
          const double a12 = line_angle_between(planes[j].normal, planes[k].normal);
          if (std::max({a01, a02, a12}) < min_pair_angle) {
            continue;
          }
          const size_t total = planes[i].inliers + planes[j].inliers + planes[k].inliers;
          if (!best_indices.has_value() || total > best_inliers) {
            best_indices = std::array<size_t, 3>{{i, j, k}};
            best_inliers = total;
          }
        }
      }
    }
    if (!best_indices.has_value()) {
      return std::nullopt;
    }

    std::vector<ScanPlane> selected;
    selected.reserve(3U);
    for (const size_t index : *best_indices) {
      selected.push_back(planes[index]);
    }
    return selected;
  }

  bool bim_combo_has_nonparallel_pair(const std::array<int, 3> & indices) const
  {
    const double min_pair_angle = deg_to_rad(params_.min_pair_angle_deg);
    for (size_t i = 0U; i < 3U; ++i) {
      for (size_t j = i + 1U; j < 3U; ++j) {
        if (line_angle_between(
            bim_planes_[static_cast<size_t>(indices[i])].normal,
            bim_planes_[static_cast<size_t>(indices[j])].normal) >= min_pair_angle)
        {
          return true;
        }
      }
    }
    return false;
  }

  void push_bounded_candidate(std::vector<Candidate> * candidates, Candidate candidate) const
  {
    candidates->push_back(std::move(candidate));
    const size_t keep = static_cast<size_t>(params_.max_geometric_candidates);
    if (candidates->size() <= keep * 2U) {
      return;
    }
    std::nth_element(
      candidates->begin(), candidates->begin() + static_cast<std::ptrdiff_t>(keep),
      candidates->end(),
      [](const Candidate & a, const Candidate & b) {
        return a.geometric_score < b.geometric_score;
      });
    candidates->resize(keep);
  }

  std::vector<Candidate> generate_geometric_candidates(
    const std::vector<ScanPlane> & scan_planes) const
  {
    std::vector<Candidate> candidates;
    const double max_normal_error = deg_to_rad(params_.max_normal_angle_deg);
    size_t tested = 0U;
    size_t normal_pass = 0U;
    size_t singular_reject = 0U;
    size_t nonfinite_reject = 0U;
    size_t occupied_reject = 0U;

    for (size_t i = 0U; i + 2U < bim_planes_.size(); ++i) {
      for (size_t j = i + 1U; j + 1U < bim_planes_.size(); ++j) {
        for (size_t k = j + 1U; k < bim_planes_.size(); ++k) {
          std::array<int, 3> combo{{
            static_cast<int>(i), static_cast<int>(j), static_cast<int>(k)}};
          if (!bim_combo_has_nonparallel_pair(combo)) {
            continue;
          }

          std::array<int, 3> perm{{combo[0], combo[1], combo[2]}};
          std::sort(perm.begin(), perm.end());
          do {
            for (int mask = 0; mask < 8; ++mask) {
              ++tested;
              std::array<int, 3> signs{{1, 1, 1}};
              std::array<double, 3> yaw_values{{0.0, 0.0, 0.0}};
              double sin_sum = 0.0;
              double cos_sum = 0.0;
              for (size_t p = 0U; p < 3U; ++p) {
                signs[p] = (mask & (1 << static_cast<int>(p))) ? -1 : 1;
                const Eigen::Vector2d oriented_scan =
                  static_cast<double>(signs[p]) * scan_planes[p].normal;
                const auto & bim = bim_planes_[static_cast<size_t>(perm[p])];
                yaw_values[p] = normalize_angle(
                  std::atan2(bim.normal.y(), bim.normal.x()) -
                  std::atan2(oriented_scan.y(), oriented_scan.x()));
                sin_sum += std::sin(yaw_values[p]);
                cos_sum += std::cos(yaw_values[p]);
              }

              const double yaw = normalize_angle(std::atan2(sin_sum, cos_sum));
              double normal_error_sum = 0.0;
              bool normal_ok = true;
              for (size_t p = 0U; p < 3U; ++p) {
                const Eigen::Vector2d oriented_scan =
                  static_cast<double>(signs[p]) * scan_planes[p].normal;
                const auto & bim = bim_planes_[static_cast<size_t>(perm[p])];
                const double error =
                  oriented_angle_between(rotate2d(oriented_scan, yaw), bim.normal);
                if (error > max_normal_error ||
                  std::abs(angle_delta(yaw_values[p], yaw)) > max_normal_error)
                {
                  normal_ok = false;
                  break;
                }
                normal_error_sum += error;
              }
              if (!normal_ok) {
                continue;
              }
              ++normal_pass;

              Eigen::Matrix<double, 3, 2> a;
              Eigen::Vector3d b;
              for (size_t p = 0U; p < 3U; ++p) {
                const auto & bim = bim_planes_[static_cast<size_t>(perm[p])];
                a(static_cast<int>(p), 0) = bim.normal.x();
                a(static_cast<int>(p), 1) = bim.normal.y();
                b(static_cast<int>(p)) =
                  bim.offset - static_cast<double>(signs[p]) * scan_planes[p].offset;
              }

              Eigen::JacobiSVD<Eigen::Matrix<double, 3, 2>> svd(
                a, Eigen::ComputeFullU | Eigen::ComputeFullV);
              if (svd.singularValues().size() < 2 ||
                svd.singularValues()(1) < 1.0e-6)
              {
                ++singular_reject;
                continue;
              }
              const Eigen::Vector2d t = svd.solve(b);
              if (!t.allFinite()) {
                ++nonfinite_reject;
                continue;
              }
              if (!g_occ_.is_non_occupied(t.x(), t.y())) {
                ++occupied_reject;
                continue;
              }

              const Eigen::Vector3d residual = a * t - b;
              Candidate candidate;
              candidate.pose = Pose2D{t.x(), t.y(), yaw};
              candidate.bim_indices = perm;
              candidate.signs = signs;
              candidate.normal_error_rad = normal_error_sum / 3.0;
              candidate.line_error_m = residual.cwiseAbs().mean();
              candidate.geometric_score =
                candidate.line_error_m + 0.25 * candidate.normal_error_rad;
              push_bounded_candidate(&candidates, std::move(candidate));
            }
          } while (std::next_permutation(perm.begin(), perm.end()));
        }
      }
    }

    std::sort(
      candidates.begin(), candidates.end(),
      [](const Candidate & a, const Candidate & b) {
        return a.geometric_score < b.geometric_score;
      });
    if (candidates.size() > static_cast<size_t>(params_.max_geometric_candidates)) {
      candidates.resize(static_cast<size_t>(params_.max_geometric_candidates));
    }
    RCLCPP_INFO(
      get_logger(),
      "geometric candidates=%zu tested=%zu normal_pass=%zu singular=%zu nonfinite=%zu occ_reject=%zu",
      candidates.size(), tested, normal_pass, singular_reject, nonfinite_reject,
      occupied_reject);
    return candidates;
  }

  DistanceQuality evaluate_distance_quality(const Pose2D & pose) const
  {
    DistanceQuality quality;
    if (validation_points_.empty()) {
      return quality;
    }
    double residual_sum = 0.0;
    for (const auto & point : validation_points_) {
      ++quality.sampled_points;
      const Eigen::Vector2d world = transform_point(pose, point);
      const auto distance = g_dist_.value_at(world.x(), world.y());
      if (!distance.has_value() || !std::isfinite(*distance)) {
        continue;
      }
      if (*distance <= params_.wall_inlier_dist_m) {
        ++quality.inliers;
        residual_sum += *distance;
      }
    }

    if (quality.sampled_points > 0U) {
      quality.wall_inlier_ratio =
        static_cast<double>(quality.inliers) / static_cast<double>(quality.sampled_points);
    }
    if (quality.inliers > 0U) {
      quality.mean_residual = residual_sum / static_cast<double>(quality.inliers);
      quality.confidence = std::clamp(
        quality.wall_inlier_ratio * std::exp(-quality.mean_residual / 0.10), 0.0, 1.0);
    }
    return quality;
  }

  void validate_and_refine_candidates(std::vector<Candidate> * candidates)
  {
    for (auto & candidate : *candidates) {
      candidate.quality = evaluate_distance_quality(candidate.pose);
    }
    std::sort(
      candidates->begin(), candidates->end(),
      [](const Candidate & a, const Candidate & b) {
        return a.quality.confidence > b.quality.confidence;
      });
    if (candidates->size() > static_cast<size_t>(params_.top_icp_candidates)) {
      candidates->resize(static_cast<size_t>(params_.top_icp_candidates));
    }

    for (auto & candidate : *candidates) {
      const IcpResult icp = run_icp(validation_points_, candidate.pose, params_.icp_max_iter);
      if (!icp.success) {
        candidate.failure_reason = icp.failure_reason;
        continue;
      }
      candidate.icp_success = true;
      candidate.pose = icp.pose;
      candidate.quality = evaluate_distance_quality(candidate.pose);
    }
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

  IcpStats build_icp_system(
    const std::vector<Eigen::Vector2d> & points, const Pose2D & pose) const
  {
    IcpStats stats;
    stats.abs_residuals.reserve(points.size());
    for (const auto & p_base : points) {
      const Eigen::Vector2d p_map = transform_point(pose, p_base);
      int line_index = -1;
      double residual = 0.0;
      if (!nearest_line(p_map, &line_index, &residual)) {
        continue;
      }
      const auto & line = wall_lines_[static_cast<size_t>(line_index)];
      const Eigen::Vector2d yaw_term = rotate2d(p_base, pose.yaw + kPi * 0.5);
      Eigen::RowVector3d jacobian;
      jacobian << line.normal.x(), line.normal.y(), line.normal.dot(yaw_term);
      stats.hessian.noalias() += jacobian.transpose() * jacobian;
      stats.gradient.noalias() += jacobian.transpose() * residual;
      stats.sum_sq_residual += residual * residual;
      stats.abs_residuals.push_back(std::abs(residual));
      ++stats.correspondences;
    }
    if (stats.correspondences > 0U) {
      stats.mean_abs_residual = std::accumulate(
        stats.abs_residuals.begin(), stats.abs_residuals.end(), 0.0) /
        static_cast<double>(stats.correspondences);
    }
    return stats;
  }

  IcpResult run_icp(
    const std::vector<Eigen::Vector2d> & points, const Pose2D & initial_pose,
    int max_iter) const
  {
    IcpResult result;
    result.pose = initial_pose;

    Pose2D pose = initial_pose;
    double previous_mean = std::numeric_limits<double>::infinity();
    for (int iter = 0; iter < max_iter; ++iter) {
      IcpStats stats = build_icp_system(points, pose);
      if (stats.correspondences < static_cast<size_t>(params_.min_icp_correspondences)) {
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
    if (final_stats.correspondences < static_cast<size_t>(params_.min_icp_correspondences)) {
      result.failure_reason = "icp_too_few_correspondences";
      return result;
    }
    result.success = true;
    return result;
  }

  geometry_msgs::msg::PoseWithCovarianceStamped make_pose_msg(
    const Pose2D & pose, bool success, const rclcpp::Time & stamp) const
  {
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = params_.map_frame;
    msg.pose.pose.position.x = pose.x;
    msg.pose.pose.position.y = pose.y;
    msg.pose.pose.position.z = 0.0;
    msg.pose.pose.orientation = quaternion_from_yaw(pose.yaw);
    msg.pose.covariance.fill(0.0);
    const double xy_cov = success ? 0.05 : kLargeCovariance;
    const double yaw_cov = success ? 0.05 : kLargeCovariance;
    msg.pose.covariance[0] = xy_cov;
    msg.pose.covariance[7] = xy_cov;
    msg.pose.covariance[14] = kLargeCovariance;
    msg.pose.covariance[21] = kLargeCovariance;
    msg.pose.covariance[28] = kLargeCovariance;
    msg.pose.covariance[35] = yaw_cov;
    return msg;
  }

  void fill_status_pose(
    geometry_msgs::msg::PoseWithCovariance * out, const Pose2D & pose, bool success) const
  {
    out->pose.position.x = pose.x;
    out->pose.position.y = pose.y;
    out->pose.position.z = 0.0;
    out->pose.orientation = quaternion_from_yaw(pose.yaw);
    out->covariance.fill(0.0);
    const double xy_cov = success ? 0.05 : kLargeCovariance;
    const double yaw_cov = success ? 0.05 : kLargeCovariance;
    out->covariance[0] = xy_cov;
    out->covariance[7] = xy_cov;
    out->covariance[14] = kLargeCovariance;
    out->covariance[21] = kLargeCovariance;
    out->covariance[28] = kLargeCovariance;
    out->covariance[35] = yaw_cov;
  }

  void publish_failure(
    const std::string & reason, const std::vector<ScanPlane> & scan_planes,
    const std::optional<Candidate> & best)
  {
    if (best.has_value()) {
      publish_result(false, reason, scan_planes, *best);
      return;
    }

    const auto stamp = now();
    LocalizationStatusMsg status;
    status.header.stamp = stamp;
    status.header.frame_id = params_.map_frame;
    status.status = LocalizationStatusMsg::STATUS_FAILURE;
    status.failure_reason = reason;
    status.confidence = 0.0F;
    status.num_candidates_passed = 0U;
    fill_status_pose(&status.best_pose, Pose2D{}, false);
    status_pub_->publish(status);
    publish_markers(stamp, scan_planes, std::nullopt, false);
    RCLCPP_WARN(get_logger(), "plane init failed: %s", reason.c_str());
  }

  void publish_result(
    bool success, const std::string & reason, const std::vector<ScanPlane> & scan_planes,
    const Candidate & best)
  {
    const auto stamp = now();
    const auto pose_msg = make_pose_msg(best.pose, success, stamp);
    pose_pub_->publish(pose_msg);

    LocalizationStatusMsg status;
    status.header = pose_msg.header;
    status.status = success ?
      LocalizationStatusMsg::STATUS_SUCCESS : LocalizationStatusMsg::STATUS_FAILURE;
    status.failure_reason = success ? "" : reason;
    status.confidence = static_cast<float>(best.quality.confidence);
    status.num_candidates_passed = num_candidates_passed_;
    fill_status_pose(&status.best_pose, best.pose, success);
    status_pub_->publish(status);
    publish_markers(stamp, scan_planes, best, success);

    if (success) {
      RCLCPP_INFO(
        get_logger(),
        "plane init SUCCESS: x=%.3f y=%.3f yaw=%.3f conf=%.3f ratio=%.3f mean=%.3f passed=%u",
        best.pose.x, best.pose.y, best.pose.yaw, best.quality.confidence,
        best.quality.wall_inlier_ratio, best.quality.mean_residual, num_candidates_passed_);
    } else {
      RCLCPP_WARN(
        get_logger(),
        "plane init FAILURE: %s best x=%.3f y=%.3f yaw=%.3f conf=%.3f ratio=%.3f mean=%.3f",
        reason.c_str(), best.pose.x, best.pose.y, best.pose.yaw, best.quality.confidence,
        best.quality.wall_inlier_ratio, best.quality.mean_residual);
    }
  }

  int bim_element_index_for_candidate(const Candidate & candidate, size_t slot) const
  {
    if (slot >= candidate.bim_indices.size()) {
      return -1;
    }
    const int index = candidate.bim_indices[slot];
    if (index < 0 || index >= static_cast<int>(bim_planes_.size())) {
      return -1;
    }
    return bim_planes_[static_cast<size_t>(index)].element_index;
  }

  void write_candidate_outputs(
    const std::vector<Candidate> & candidates, bool success, const std::string & reason) const
  {
    if (!params_.write_candidates) {
      return;
    }
    try {
      const fs::path dir(params_.output_dir);
      fs::create_directories(dir);

      const fs::path csv_path = dir / "candidates.csv";
      std::ofstream csv(csv_path);
      if (!csv) {
        RCLCPP_WARN(
          get_logger(), "failed to open candidate csv for writing: %s",
          csv_path.string().c_str());
        return;
      }
      csv << std::fixed << std::setprecision(6);
      csv
        << "rank,x,y,yaw_rad,yaw_deg,confidence,wall_inlier_ratio,mean_residual,"
        << "sampled_points,inliers,geometric_score,normal_error_deg,line_error_m,"
        << "icp_success,passes,bim_index_0,bim_index_1,bim_index_2,"
        << "bim_element_0,bim_element_1,bim_element_2,sign_0,sign_1,sign_2,"
        << "failure_reason\n";
      const size_t limit = std::min(
        candidates.size(), static_cast<size_t>(params_.output_max_candidates));
      for (size_t i = 0U; i < limit; ++i) {
        const auto & candidate = candidates[i];
        const bool passes = candidate.quality.passes(
          params_.wall_inlier_ratio_thresh, params_.mean_residual_thresh_m);
        csv
          << (i + 1U) << ','
          << candidate.pose.x << ','
          << candidate.pose.y << ','
          << candidate.pose.yaw << ','
          << candidate.pose.yaw * 180.0 / kPi << ','
          << candidate.quality.confidence << ','
          << candidate.quality.wall_inlier_ratio << ','
          << candidate.quality.mean_residual << ','
          << candidate.quality.sampled_points << ','
          << candidate.quality.inliers << ','
          << candidate.geometric_score << ','
          << candidate.normal_error_rad * 180.0 / kPi << ','
          << candidate.line_error_m << ','
          << (candidate.icp_success ? 1 : 0) << ','
          << (passes ? 1 : 0) << ','
          << candidate.bim_indices[0] << ','
          << candidate.bim_indices[1] << ','
          << candidate.bim_indices[2] << ','
          << bim_element_index_for_candidate(candidate, 0U) << ','
          << bim_element_index_for_candidate(candidate, 1U) << ','
          << bim_element_index_for_candidate(candidate, 2U) << ','
          << candidate.signs[0] << ','
          << candidate.signs[1] << ','
          << candidate.signs[2] << ','
          << candidate.failure_reason << '\n';
      }

      const fs::path summary_path = dir / "summary.yaml";
      std::ofstream summary(summary_path);
      if (summary) {
        summary << std::fixed << std::setprecision(6);
        summary << "success: " << (success ? "true" : "false") << "\n";
        summary << "reason: \"" << reason << "\"\n";
        summary << "num_candidates: " << candidates.size() << "\n";
        summary << "num_candidates_written: " << limit << "\n";
        summary << "num_candidates_passed: " << num_candidates_passed_ << "\n";
        if (!candidates.empty()) {
          const auto & best = candidates.front();
          summary << "best:\n";
          summary << "  x: " << best.pose.x << "\n";
          summary << "  y: " << best.pose.y << "\n";
          summary << "  yaw_rad: " << best.pose.yaw << "\n";
          summary << "  yaw_deg: " << best.pose.yaw * 180.0 / kPi << "\n";
          summary << "  confidence: " << best.quality.confidence << "\n";
          summary << "  wall_inlier_ratio: " << best.quality.wall_inlier_ratio << "\n";
          summary << "  mean_residual: " << best.quality.mean_residual << "\n";
        }
      }
      if (!candidates.empty()) {
        write_debug_cloud_outputs(dir, candidates.front(), selected_scan_planes_);
      }
      RCLCPP_INFO(
        get_logger(), "wrote plane init candidates: %s", csv_path.string().c_str());
    } catch (const std::exception & ex) {
      RCLCPP_WARN(get_logger(), "failed to write candidate outputs: %s", ex.what());
    }
  }

  void write_debug_cloud_outputs(
    const fs::path & dir, const Candidate & best,
    const std::vector<ScanPlane> & scan_planes) const
  {
    if (!params_.write_debug_cloud) {
      return;
    }

    const fs::path points_path = dir / "accumulated_points_map.csv";
    std::ofstream points(points_path);
    if (!points) {
      RCLCPP_WARN(
        get_logger(), "failed to open debug point csv for writing: %s",
        points_path.string().c_str());
      return;
    }
    points << std::fixed << std::setprecision(6);
    points << "local_x,local_y,local_z,map_x,map_y,map_z\n";
    if (accumulated_cloud_ && !accumulated_cloud_->empty()) {
      const size_t max_points = static_cast<size_t>(params_.output_max_debug_points);
      const size_t step = std::max<size_t>(
        1U, (accumulated_cloud_->size() + max_points - 1U) / max_points);
      for (size_t i = 0U; i < accumulated_cloud_->size(); i += step) {
        const auto & point = accumulated_cloud_->points[i];
        const Eigen::Vector2d map_xy =
          transform_point(best.pose, Eigen::Vector2d(point.x, point.y));
        points
          << point.x << ','
          << point.y << ','
          << point.z << ','
          << map_xy.x() << ','
          << map_xy.y() << ','
          << point.z << '\n';
      }
    }

    const fs::path planes_path = dir / "scan_planes_base.csv";
    std::ofstream planes(planes_path);
    if (planes) {
      planes << std::fixed << std::setprecision(6);
      planes
        << "rank,normal_x,normal_y,offset,inliers,p1_x,p1_y,p2_x,p2_y,"
        << "map_p1_x,map_p1_y,map_p2_x,map_p2_y\n";
      for (size_t i = 0U; i < scan_planes.size(); ++i) {
        const auto & plane = scan_planes[i];
        const Eigen::Vector2d map_p1 = transform_point(best.pose, plane.p1);
        const Eigen::Vector2d map_p2 = transform_point(best.pose, plane.p2);
        planes
          << (i + 1U) << ','
          << plane.normal.x() << ','
          << plane.normal.y() << ','
          << plane.offset << ','
          << plane.inliers << ','
          << plane.p1.x() << ','
          << plane.p1.y() << ','
          << plane.p2.x() << ','
          << plane.p2.y() << ','
          << map_p1.x() << ','
          << map_p1.y() << ','
          << map_p2.x() << ','
          << map_p2.y() << '\n';
      }
    }

    const fs::path matched_path = dir / "matched_bim_planes.csv";
    std::ofstream matched(matched_path);
    if (matched) {
      matched << std::fixed << std::setprecision(6);
      matched << "slot,bim_index,element_index,p1_x,p1_y,p2_x,p2_y,length,sign\n";
      for (size_t i = 0U; i < best.bim_indices.size(); ++i) {
        const int index = best.bim_indices[i];
        if (index < 0 || index >= static_cast<int>(bim_planes_.size())) {
          continue;
        }
        const auto & plane = bim_planes_[static_cast<size_t>(index)];
        matched
          << i << ','
          << index << ','
          << plane.element_index << ','
          << plane.p1.x() << ','
          << plane.p1.y() << ','
          << plane.p2.x() << ','
          << plane.p2.y() << ','
          << plane.length << ','
          << best.signs[i] << '\n';
      }
    }
  }

  visualization_msgs::msg::Marker base_marker(
    const rclcpp::Time & stamp, const std::string & frame, const std::string & ns,
    int id, int type) const
  {
    visualization_msgs::msg::Marker marker;
    marker.header.stamp = stamp;
    marker.header.frame_id = frame;
    marker.ns = ns;
    marker.id = id;
    marker.type = type;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.04;
    marker.scale.y = 0.04;
    marker.scale.z = 0.04;
    return marker;
  }

  void set_color(
    visualization_msgs::msg::Marker * marker, float r, float g, float b, float a) const
  {
    marker->color.r = r;
    marker->color.g = g;
    marker->color.b = b;
    marker->color.a = a;
  }

  void add_plane_rect_points(
    visualization_msgs::msg::Marker * marker, const Eigen::Vector2d & p1,
    const Eigen::Vector2d & p2, double z_min, double z_max) const
  {
    marker->points.push_back(make_point(p1.x(), p1.y(), z_min));
    marker->points.push_back(make_point(p2.x(), p2.y(), z_min));
    marker->points.push_back(make_point(p1.x(), p1.y(), z_max));
    marker->points.push_back(make_point(p2.x(), p2.y(), z_max));
    marker->points.push_back(make_point(p1.x(), p1.y(), z_min));
    marker->points.push_back(make_point(p1.x(), p1.y(), z_max));
    marker->points.push_back(make_point(p2.x(), p2.y(), z_min));
    marker->points.push_back(make_point(p2.x(), p2.y(), z_max));
  }

  void publish_markers(
    const rclcpp::Time & stamp, const std::vector<ScanPlane> & scan_planes,
    const std::optional<Candidate> & best, bool success)
  {
    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;
    clear.header.stamp = stamp;
    clear.header.frame_id = params_.map_frame;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);

    int id = 0;
    for (const auto & plane : scan_planes) {
      auto marker = base_marker(
        stamp, params_.base_frame, "scan_planes", id++,
        visualization_msgs::msg::Marker::LINE_LIST);
      marker.scale.x = 0.035;
      set_color(&marker, 0.1F, 0.7F, 1.0F, 0.95F);
      add_plane_rect_points(&marker, plane.p1, plane.p2, params_.z_min_m, params_.z_max_m);
      array.markers.push_back(marker);
    }

    if (best.has_value()) {
      for (size_t i = 0U; i < best->bim_indices.size(); ++i) {
        const int bim_index = best->bim_indices[i];
        if (bim_index < 0 || bim_index >= static_cast<int>(bim_planes_.size())) {
          continue;
        }
        const auto & plane = bim_planes_[static_cast<size_t>(bim_index)];
        auto marker = base_marker(
          stamp, params_.map_frame, "bim_matched_planes", static_cast<int>(i),
          visualization_msgs::msg::Marker::LINE_LIST);
        marker.scale.x = 0.055;
        set_color(&marker, 1.0F, 0.55F, 0.05F, 0.95F);
        add_plane_rect_points(&marker, plane.p1, plane.p2, 0.05, 2.20);
        array.markers.push_back(marker);
      }

      auto arrow = base_marker(
        stamp, params_.map_frame, "best_pose", 0, visualization_msgs::msg::Marker::ARROW);
      arrow.scale.x = 0.08;
      arrow.scale.y = 0.16;
      arrow.scale.z = 0.20;
      set_color(&arrow, success ? 0.1F : 1.0F, success ? 0.85F : 0.1F, 0.1F, 0.95F);
      arrow.points.push_back(make_point(best->pose.x, best->pose.y, 0.12));
      arrow.points.push_back(make_point(
        best->pose.x + 0.9 * std::cos(best->pose.yaw),
        best->pose.y + 0.9 * std::sin(best->pose.yaw), 0.12));
      array.markers.push_back(arrow);
    }

    markers_pub_->publish(array);
  }

  Params params_;
  rclcpp::Time start_time_;
  bool processed_{false};
  bool logged_tf_source_{false};
  bool logged_fallback_source_{false};
  uint32_t num_candidates_passed_{0U};

  Eigen::Isometry3d fallback_base_from_lidar_{Eigen::Isometry3d::Identity()};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  pcl::PointCloud<pcl::PointXYZ>::Ptr accumulated_cloud_;
  std::vector<Eigen::Vector2d> validation_points_;
  std::vector<ScanPlane> last_scan_planes_;
  std::vector<ScanPlane> selected_scan_planes_;

  std::unordered_map<int, SemWallAccumulator> sem_by_element_;
  std::vector<BIMPlane> bim_planes_;
  std::vector<LineSegment> wall_lines_;
  std::unordered_map<int64_t, std::vector<int>> line_grid_;
  FloatGrid g_dist_;
  OccGrid g_occ_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<LocalizationStatusMsg>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<BimPlaneInitNode>());
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("bim_plane_init"), "%s", ex.what());
  }
  rclcpp::shutdown();
  return 0;
}
