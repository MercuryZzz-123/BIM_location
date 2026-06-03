#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "bim_msgs/msg/candidate_list.hpp"
#include "bim_msgs/msg/localization_status.hpp"
#include "bim_msgs/msg/pose2_d_hypothesis.hpp"
#include "bim_msgs/msg/scan_features2_d.hpp"
#include "cnpy.h"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"

namespace fs = std::filesystem;
using json = nlohmann::json;

namespace
{
constexpr const char * kMapFrame = "map_bim";
constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kLargeCovariance = 1.0e6;

using CandidateListMsg = bim_msgs::msg::CandidateList;
using HypothesisMsg = bim_msgs::msg::Pose2DHypothesis;
using LocalizationStatusMsg = bim_msgs::msg::LocalizationStatus;
using ScanFeaturesMsg = bim_msgs::msg::ScanFeatures2D;
using InitPoseMsg = geometry_msgs::msg::PoseWithCovarianceStamped;

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Params
{
  std::string bim_data_dir;
  std::string scan_features_topic;
  std::string init_candidates_topic;
  std::string localization_status_topic;
  std::string init_pose_topic;

  bool room_containment_enabled{true};

  double tau_wall_m{0.20};
  double sample_spacing_m{0.20};
  int wall_sample_count{2000};
  double min_wall_inlier_ratio{0.10};

  int icp_sample_count{2000};
  int icp_max_iterations{10};
  double convergence_dx{1.0e-3};
  double icp_search_radius_m{0.50};
  int min_icp_inliers{20};
  double max_delta_translation_m{1.0};
  double max_delta_yaw_rad{10.0 * kPi / 180.0};
  double max_residual_median_m{0.30};

  int free_space_ray_sample_count{500};
  double ray_end_buffer_m{0.10};
  double dda_step_factor{0.5};
  double max_free_conflict_ratio{0.30};

  double line_alignment_max_dist_m{0.50};
  double line_alignment_max_angle_rad{12.0 * kPi / 180.0};
  double min_line_alignment_ratio{0.10};

  double weight_wall_inlier{1.0};
  double weight_line_alignment{1.0};
  double weight_icp_inlier{0.5};
  double weight_free_conflict{-1.0};
  double weight_wall_dist_norm{-0.5};

  double score_pass{0.15};
  double score_margin{0.20};

  bool publish_init_pose{true};
  int diag_top_k{10};
};

struct OccGrid
{
  std::vector<uint8_t> data;
  size_t width{};
  size_t height{};
  double resolution{};
  Eigen::Vector2d origin{0.0, 0.0};

  std::optional<uint8_t> value_at(double x, double y) const
  {
    if (resolution <= 0.0 || width == 0U || height == 0U) {
      return std::nullopt;
    }
    const int col = static_cast<int>(std::floor((x - origin.x()) / resolution));
    const int row = static_cast<int>(std::floor((y - origin.y()) / resolution));
    if (row < 0 || col < 0 || row >= static_cast<int>(height) ||
      col >= static_cast<int>(width))
    {
      return std::nullopt;
    }
    return data[static_cast<size_t>(row) * width + static_cast<size_t>(col)];
  }

  bool is_free(double x, double y) const
  {
    const auto value = value_at(x, y);
    return value.has_value() && *value == 0U;
  }
};

struct DistField
{
  std::vector<float> data;
  size_t width{};
  size_t height{};
  double resolution{};
  Eigen::Vector2d origin{0.0, 0.0};

  std::optional<double> distance_at(double x, double y) const
  {
    if (resolution <= 0.0 || width == 0U || height == 0U) {
      return std::nullopt;
    }
    const int col = static_cast<int>(std::lround((x - origin.x()) / resolution));
    const int row = static_cast<int>(std::lround((y - origin.y()) / resolution));
    if (row < 0 || col < 0 || row >= static_cast<int>(height) ||
      col >= static_cast<int>(width))
    {
      return std::nullopt;
    }
    const double value = data[static_cast<size_t>(row) * width + static_cast<size_t>(col)];
    if (!std::isfinite(value)) {
      return std::nullopt;
    }
    return value;
  }
};

struct Room
{
  int id{};
  std::vector<Eigen::Vector2d> polygon;
};

struct WallLine
{
  Eigen::Vector2d p1{0.0, 0.0};
  Eigen::Vector2d p2{0.0, 0.0};
  Eigen::Vector2d direction{1.0, 0.0};
  Eigen::Vector2d normal{0.0, 1.0};
  double length{};
};

struct LineMatch
{
  int index{-1};
  double signed_residual{0.0};
  double distance{std::numeric_limits<double>::infinity()};
};

struct WallMetrics
{
  size_t valid{0U};
  size_t inliers{0U};
  double inlier_ratio{0.0};
  double median_distance{std::numeric_limits<double>::infinity()};
  double inlier_median_distance{std::numeric_limits<double>::infinity()};
  std::vector<double> abs_residuals;
  std::vector<double> inlier_residuals;
};

struct FreeSpaceMetrics
{
  size_t valid{0U};
  size_t conflicts{0U};
  double conflict_ratio{1.0};
};

struct ScanLine
{
  Eigen::Vector2d p1{0.0, 0.0};
  Eigen::Vector2d p2{0.0, 0.0};
  Eigen::Vector2d direction{1.0, 0.0};
  double length{0.0};
};

struct LineAlignmentMetrics
{
  size_t valid{0U};
  size_t inliers{0U};
  double total_length{0.0};
  double inlier_length{0.0};
  double inlier_ratio{0.0};
  double median_angle_error{std::numeric_limits<double>::infinity()};
  std::vector<double> angle_errors;
};

struct IcpStats
{
  size_t correspondences{0U};
  Eigen::Matrix3d hessian{Eigen::Matrix3d::Zero()};
  Eigen::Vector3d gradient{Eigen::Vector3d::Zero()};
  std::vector<double> abs_residuals;
};

struct IcpResult
{
  bool success{false};
  Pose2D pose;
  int iterations{0};
  size_t correspondences{0U};
  double delta_translation{0.0};
  double delta_yaw{0.0};
  double residual_median{std::numeric_limits<double>::infinity()};
  double inlier_ratio{0.0};
  Eigen::Matrix3d covariance{Eigen::Matrix3d::Identity() * kLargeCovariance};
  std::string failure_reason;
};

struct CandidateEval
{
  size_t index{};
  HypothesisMsg hough;
  Pose2D initial_pose;
  Pose2D refined_pose;
  bool origin_in_room{false};
  bool origin_free{false};
  WallMetrics wall_before;
  WallMetrics wall_after;
  FreeSpaceMetrics free_space;
  LineAlignmentMetrics line_alignment;
  IcpResult icp;
  bool passed{false};
  double score{-std::numeric_limits<double>::infinity()};
  std::string reject_reason;
};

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
  require_rank(arr, name, 1U);
  require_word_size(arr, name, bytes);
  if (arr.shape[0] != n) {
    throw std::runtime_error(name + " length mismatch");
  }
}

void require_shape_2d(
  const cnpy::NpyArray & arr, const std::string & name, size_t cols, size_t bytes)
{
  require_rank(arr, name, 2U);
  require_word_size(arr, name, bytes);
  if (arr.shape[1] != cols) {
    throw std::runtime_error(name + " column mismatch");
  }
}

float scalar_float(const cnpy::NpyArray & arr, const std::string & name)
{
  require_rank(arr, name, 0U);
  require_word_size(arr, name, sizeof(float));
  return arr.data<float>()[0];
}

double normalize_angle(double angle)
{
  angle = std::fmod(angle + kPi, kTwoPi);
  if (angle < 0.0) {
    angle += kTwoPi;
  }
  return angle - kPi;
}

double angle_delta(double lhs, double rhs)
{
  return normalize_angle(lhs - rhs);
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

double median(std::vector<double> values)
{
  if (values.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  const size_t mid = values.size() / 2U;
  std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid), values.end());
  double result = values[mid];
  if ((values.size() % 2U) == 0U) {
    const auto max_lower = std::max_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid));
    result = (*max_lower + result) * 0.5;
  }
  return result;
}

int grid_index(double value, double cell_m)
{
  return static_cast<int>(std::floor(value / cell_m));
}

int64_t pack_cell_key(int ix, int iy)
{
  const uint64_t key =
    (static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32U) |
    static_cast<uint32_t>(iy);
  return static_cast<int64_t>(key);
}

bool same_stamp(const builtin_interfaces::msg::Time & lhs, const builtin_interfaces::msg::Time & rhs)
{
  return lhs.sec == rhs.sec && lhs.nanosec == rhs.nanosec;
}

class VerifierNode : public rclcpp::Node
{
public:
  VerifierNode()
  : rclcpp::Node("bim_verifier")
  {
    params_ = load_params();
    load_maps();
    build_l_map_grid();

    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    status_pub_ = create_publisher<LocalizationStatusMsg>(
      params_.localization_status_topic, qos);
    init_pose_pub_ = create_publisher<InitPoseMsg>(params_.init_pose_topic, qos);
    scan_sub_ = create_subscription<ScanFeaturesMsg>(
      params_.scan_features_topic, qos,
      [this](const ScanFeaturesMsg::SharedPtr msg) {
        latest_scan_ = msg;
      });
    candidates_sub_ = create_subscription<CandidateListMsg>(
      params_.init_candidates_topic, qos,
      [this](const CandidateListMsg::SharedPtr msg) {
        latest_candidates_ = msg;
        verify_and_publish(*msg);
      });

    RCLCPP_INFO(
      get_logger(),
      "bim_verifier ready: data_dir=%s topics(scan=%s candidates=%s status=%s init_pose=%s) "
      "wall(tau=%.2f min_inlier=%.2f) free_space(rays=%d max_conflict=%.2f) "
      "line_align(max_dist=%.2f max_angle=%.1fdeg min_ratio=%.2f) "
      "icp(max_iter=%d min_inliers=%d max_residual=%.2f) "
      "decision(S_pass=%.2f S_margin=%.2f)",
      params_.bim_data_dir.c_str(), params_.scan_features_topic.c_str(),
      params_.init_candidates_topic.c_str(), params_.localization_status_topic.c_str(),
      params_.init_pose_topic.c_str(), params_.tau_wall_m, params_.min_wall_inlier_ratio,
      params_.free_space_ray_sample_count, params_.max_free_conflict_ratio,
      params_.line_alignment_max_dist_m, params_.line_alignment_max_angle_rad * 180.0 / kPi,
      params_.min_line_alignment_ratio,
      params_.icp_max_iterations, params_.min_icp_inliers, params_.max_residual_median_m,
      params_.score_pass, params_.score_margin);
  }

private:
  Params load_params()
  {
    Params params;
    params.bim_data_dir = declare_parameter<std::string>(
      "data.bim_data_dir", "/home/zyj/bim_ws/bim_offline/output");

    params.scan_features_topic =
      declare_parameter<std::string>("topics.scan_features", "/bim/scan_features");
    params.init_candidates_topic =
      declare_parameter<std::string>("topics.init_candidates", "/bim/init_candidates");
    params.localization_status_topic =
      declare_parameter<std::string>("topics.localization_status", "/bim/localization_status");
    params.init_pose_topic =
      declare_parameter<std::string>("topics.init_pose", "/bim/init_pose");

    params.room_containment_enabled =
      declare_parameter<bool>("room_containment.enabled", true);

    params.tau_wall_m = declare_parameter<double>("wall_alignment.tau_wall_m", 0.20);
    params.sample_spacing_m =
      declare_parameter<double>("wall_alignment.sample_spacing_m", 0.20);
    params.wall_sample_count = declare_parameter<int>("wall_alignment.sample_count", 2000);
    params.min_wall_inlier_ratio =
      declare_parameter<double>("wall_alignment.min_inlier_ratio", 0.10);

    params.icp_sample_count = declare_parameter<int>("short_icp.sample_count", 2000);
    params.icp_max_iterations = declare_parameter<int>("short_icp.max_iterations", 10);
    params.convergence_dx = declare_parameter<double>("short_icp.convergence_dx", 1.0e-3);
    params.icp_search_radius_m =
      declare_parameter<double>("short_icp.icp_search_radius_m", 0.50);
    params.min_icp_inliers = declare_parameter<int>("short_icp.min_inliers", 20);
    params.max_delta_translation_m =
      declare_parameter<double>("short_icp.max_delta_translation_m", 1.0);
    const double max_delta_yaw_deg =
      declare_parameter<double>("short_icp.max_delta_yaw_deg", 10.0);
    params.max_delta_yaw_rad = max_delta_yaw_deg * kPi / 180.0;
    params.max_residual_median_m =
      declare_parameter<double>("short_icp.max_residual_median_m", 0.30);

    params.free_space_ray_sample_count =
      declare_parameter<int>("free_space.ray_sample_count", 500);
    params.ray_end_buffer_m =
      declare_parameter<double>("free_space.ray_end_buffer_m", 0.10);
    params.dda_step_factor =
      declare_parameter<double>("free_space.dda_step_factor", 0.5);
    params.max_free_conflict_ratio =
      declare_parameter<double>("free_space.max_conflict_ratio", 0.30);

    params.line_alignment_max_dist_m =
      declare_parameter<double>("line_alignment.max_midpoint_dist_m", 0.50);
    const double line_alignment_max_angle_deg =
      declare_parameter<double>("line_alignment.max_angle_deg", 12.0);
    params.line_alignment_max_angle_rad = line_alignment_max_angle_deg * kPi / 180.0;
    params.min_line_alignment_ratio =
      declare_parameter<double>("line_alignment.min_inlier_ratio", 0.10);

    params.weight_wall_inlier =
      declare_parameter<double>("score.weight_wall_inlier", 1.0);
    params.weight_line_alignment =
      declare_parameter<double>("score.weight_line_alignment", 1.0);
    params.weight_icp_inlier =
      declare_parameter<double>("score.weight_icp_inlier", 0.5);
    params.weight_free_conflict =
      declare_parameter<double>("score.weight_free_conflict", -1.0);
    params.weight_wall_dist_norm =
      declare_parameter<double>("score.weight_wall_dist_norm", -0.5);

    params.score_pass = declare_parameter<double>("decision.S_pass", 0.15);
    params.score_margin = declare_parameter<double>("decision.S_margin", 0.20);

    params.publish_init_pose = declare_parameter<bool>("output.publish_init_pose", true);
    params.diag_top_k = declare_parameter<int>("output.diag_top_k", 10);
    validate_params(params);
    return params;
  }

  static void validate_params(const Params & params)
  {
    if (params.tau_wall_m <= 0.0 || params.sample_spacing_m <= 0.0 ||
      params.wall_sample_count <= 0 || params.min_wall_inlier_ratio < 0.0)
    {
      throw std::runtime_error("wall_alignment parameters are invalid");
    }
    if (params.icp_sample_count <= 0 || params.icp_max_iterations <= 0 ||
      params.convergence_dx <= 0.0 || params.icp_search_radius_m <= 0.0 ||
      params.min_icp_inliers <= 0 || params.max_delta_translation_m <= 0.0 ||
      params.max_delta_yaw_rad <= 0.0 || params.max_residual_median_m <= 0.0)
    {
      throw std::runtime_error("short_icp parameters are invalid");
    }
    if (params.free_space_ray_sample_count <= 0 || params.ray_end_buffer_m < 0.0 ||
      params.dda_step_factor <= 0.0 || params.max_free_conflict_ratio < 0.0)
    {
      throw std::runtime_error("free_space parameters are invalid");
    }
    if (params.line_alignment_max_dist_m <= 0.0 ||
      params.line_alignment_max_angle_rad <= 0.0 ||
      params.min_line_alignment_ratio < 0.0)
    {
      throw std::runtime_error("line_alignment parameters are invalid");
    }
    if (params.diag_top_k < 0) {
      throw std::runtime_error("output.diag_top_k must be >= 0");
    }
  }

  void load_maps()
  {
    const fs::path dir(params_.bim_data_dir);
    load_l_map(dir / "L_map.npz");
    load_g_occ(dir / "G_occ.npy", dir / "G_occ_meta.json");
    load_g_dist(dir / "G_dist.npz");
    load_r_map(dir / "R_map.json");
  }

  void load_l_map(const fs::path & path)
  {
    const auto archive = cnpy::npz_load(path_string(path));
    const auto & p1 = require_array(archive, "p1");
    const auto & p2 = require_array(archive, "p2");
    const auto & length = require_array(archive, "length");
    require_shape_2d(p1, "L_map.p1", 2U, sizeof(float));
    require_shape_2d(p2, "L_map.p2", 2U, sizeof(float));
    const size_t n = p1.shape[0];
    if (p2.shape[0] != n) {
      throw std::runtime_error("L_map.p2 row mismatch");
    }
    require_shape_1d(length, "L_map.length", n, sizeof(float));

    const auto * p1_data = p1.data<float>();
    const auto * p2_data = p2.data<float>();
    wall_lines_.clear();
    wall_lines_.reserve(n);
    for (size_t i = 0U; i < n; ++i) {
      const Eigen::Vector2d a(p1_data[i * 2U + 0U], p1_data[i * 2U + 1U]);
      const Eigen::Vector2d b(p2_data[i * 2U + 0U], p2_data[i * 2U + 1U]);
      const Eigen::Vector2d d = b - a;
      const double len = d.norm();
      if (len <= std::numeric_limits<double>::epsilon()) {
        continue;
      }
      WallLine line;
      line.p1 = a;
      line.p2 = b;
      line.direction = d / len;
      line.normal = Eigen::Vector2d(-d.y(), d.x()) / len;
      line.length = len;
      wall_lines_.push_back(line);
    }
    if (wall_lines_.empty()) {
      throw std::runtime_error("L_map contains no valid wall segments");
    }
    RCLCPP_INFO(get_logger(), "loaded L_map: lines=%zu", wall_lines_.size());
  }

  void load_g_occ(const fs::path & npy_path, const fs::path & meta_path)
  {
    const auto grid = cnpy::npy_load(path_string(npy_path));
    require_rank(grid, "G_occ", 2U);
    require_word_size(grid, "G_occ", sizeof(uint8_t));
    const auto meta = load_json(meta_path);
    const auto shape = meta.at("shape").get<std::vector<size_t>>();
    const auto origin = meta.at("origin").get<std::vector<double>>();
    if (shape.size() != 2U || origin.size() != 2U ||
      shape[0] != grid.shape[0] || shape[1] != grid.shape[1])
    {
      throw std::runtime_error("G_occ meta shape/origin mismatch");
    }
    g_occ_.height = grid.shape[0];
    g_occ_.width = grid.shape[1];
    g_occ_.resolution = meta.at("resolution").get<double>();
    g_occ_.origin = Eigen::Vector2d(origin[0], origin[1]);
    const auto * data = grid.data<uint8_t>();
    g_occ_.data.assign(data, data + g_occ_.width * g_occ_.height);
    RCLCPP_INFO(
      get_logger(), "loaded G_occ: width=%zu height=%zu resolution=%.3f origin=(%.3f, %.3f)",
      g_occ_.width, g_occ_.height, g_occ_.resolution, g_occ_.origin.x(), g_occ_.origin.y());
  }

  void load_g_dist(const fs::path & path)
  {
    const auto archive = cnpy::npz_load(path_string(path));
    const auto & dist = require_array(archive, "dist_m");
    const auto & origin = require_array(archive, "origin");
    const auto & resolution = require_array(archive, "resolution");
    const auto & shape = require_array(archive, "shape");
    require_rank(dist, "G_dist.dist_m", 2U);
    require_word_size(dist, "G_dist.dist_m", sizeof(float));
    require_shape_1d(origin, "G_dist.origin", 2U, sizeof(float));
    require_shape_1d(shape, "G_dist.shape", 2U, sizeof(int32_t));

    const auto * shape_data = shape.data<int32_t>();
    if (shape_data[0] < 0 || shape_data[1] < 0 ||
      static_cast<size_t>(shape_data[0]) != dist.shape[0] ||
      static_cast<size_t>(shape_data[1]) != dist.shape[1])
    {
      throw std::runtime_error("G_dist.shape does not match dist_m");
    }

    const auto * origin_data = origin.data<float>();
    g_dist_.height = dist.shape[0];
    g_dist_.width = dist.shape[1];
    g_dist_.resolution = scalar_float(resolution, "G_dist.resolution");
    g_dist_.origin = Eigen::Vector2d(origin_data[0], origin_data[1]);
    const auto * dist_data = dist.data<float>();
    g_dist_.data.assign(dist_data, dist_data + g_dist_.width * g_dist_.height);
    RCLCPP_INFO(
      get_logger(), "loaded G_dist: width=%zu height=%zu resolution=%.3f origin=(%.3f, %.3f)",
      g_dist_.width, g_dist_.height, g_dist_.resolution, g_dist_.origin.x(),
      g_dist_.origin.y());
  }

  void load_r_map(const fs::path & path)
  {
    const auto value = load_json(path);
    if (!value.contains("rooms") || !value.at("rooms").is_array()) {
      throw std::runtime_error("R_map.json missing rooms array");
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
    RCLCPP_INFO(get_logger(), "loaded R_map: rooms=%zu", rooms_.size());
  }

  void build_l_map_grid()
  {
    line_grid_.clear();
    size_t refs = 0U;
    for (size_t i = 0U; i < wall_lines_.size(); ++i) {
      const auto & line = wall_lines_[i];
      const int steps = std::max(1, static_cast<int>(std::ceil(line.length / params_.icp_search_radius_m)));
      for (int s = 0; s <= steps; ++s) {
        const double t = static_cast<double>(s) / static_cast<double>(steps);
        const Eigen::Vector2d p = line.p1 + t * (line.p2 - line.p1);
        const int ix = grid_index(p.x(), params_.icp_search_radius_m);
        const int iy = grid_index(p.y(), params_.icp_search_radius_m);
        auto & bucket = line_grid_[pack_cell_key(ix, iy)];
        const int id = static_cast<int>(i);
        if (std::find(bucket.begin(), bucket.end(), id) == bucket.end()) {
          bucket.push_back(id);
          ++refs;
        }
      }
    }
    RCLCPP_INFO(
      get_logger(), "built L_map grid: cell=%.2f cells=%zu refs=%zu",
      params_.icp_search_radius_m, line_grid_.size(), refs);
  }

  std::vector<Eigen::Vector2d> sample_scan_points(const ScanFeaturesMsg & scan, int max_count) const
  {
    std::vector<Eigen::Vector2d> points;
    for (size_t i = 0U; i < scan.wall_p1.size() && i < scan.wall_p2.size(); ++i) {
      const Eigen::Vector2d a(scan.wall_p1[i].x, scan.wall_p1[i].y);
      const Eigen::Vector2d b(scan.wall_p2[i].x, scan.wall_p2[i].y);
      const double len = (b - a).norm();
      if (!std::isfinite(len) || len <= std::numeric_limits<double>::epsilon()) {
        continue;
      }
      const int steps = std::max(1, static_cast<int>(std::ceil(len / params_.sample_spacing_m)));
      for (int s = 0; s <= steps; ++s) {
        const double t = static_cast<double>(s) / static_cast<double>(steps);
        const Eigen::Vector2d p = a + t * (b - a);
        if (std::isfinite(p.x()) && std::isfinite(p.y())) {
          points.push_back(p);
        }
      }
    }
    if (points.size() <= static_cast<size_t>(max_count)) {
      return points;
    }
    std::vector<Eigen::Vector2d> sampled;
    sampled.reserve(static_cast<size_t>(max_count));
    for (int i = 0; i < max_count; ++i) {
      const size_t index = static_cast<size_t>(
        std::floor(static_cast<double>(i) * static_cast<double>(points.size()) /
        static_cast<double>(max_count)));
      sampled.push_back(points[std::min(index, points.size() - 1U)]);
    }
    return sampled;
  }

  std::vector<ScanLine> extract_scan_lines(const ScanFeaturesMsg & scan) const
  {
    std::vector<ScanLine> lines;
    const size_t count = std::min(scan.wall_p1.size(), scan.wall_p2.size());
    lines.reserve(count);
    for (size_t i = 0U; i < count; ++i) {
      const Eigen::Vector2d a(scan.wall_p1[i].x, scan.wall_p1[i].y);
      const Eigen::Vector2d b(scan.wall_p2[i].x, scan.wall_p2[i].y);
      const Eigen::Vector2d delta = b - a;
      const double length = delta.norm();
      if (!std::isfinite(length) || length <= std::numeric_limits<double>::epsilon()) {
        continue;
      }
      ScanLine line;
      line.p1 = a;
      line.p2 = b;
      line.direction = delta / length;
      line.length = length;
      lines.push_back(line);
    }
    return lines;
  }

  bool nearest_line(const Eigen::Vector2d & point, LineMatch * match) const
  {
    const int ix = grid_index(point.x(), params_.icp_search_radius_m);
    const int iy = grid_index(point.y(), params_.icp_search_radius_m);
    std::vector<int> candidates;
    candidates.reserve(32U);
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        const auto iter = line_grid_.find(pack_cell_key(ix + dx, iy + dy));
        if (iter != line_grid_.end()) {
          candidates.insert(candidates.end(), iter->second.begin(), iter->second.end());
        }
      }
    }
    if (candidates.empty()) {
      return false;
    }
    std::sort(candidates.begin(), candidates.end());
    candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());

    LineMatch best;
    for (const int index : candidates) {
      const auto & line = wall_lines_[static_cast<size_t>(index)];
      const double t_unclamped = (point - line.p1).dot(line.direction) / line.length;
      const double t = std::clamp(t_unclamped, 0.0, 1.0);
      const Eigen::Vector2d closest = line.p1 + t * (line.p2 - line.p1);
      const double distance = (point - closest).norm();
      if (distance < best.distance) {
        best.index = index;
        best.distance = distance;
        best.signed_residual = line.normal.dot(point - line.p1);
      }
    }
    if (best.index < 0 || best.distance > params_.icp_search_radius_m) {
      return false;
    }
    *match = best;
    return true;
  }

  WallMetrics wall_metrics(const std::vector<Eigen::Vector2d> & points, const Pose2D & pose) const
  {
    WallMetrics metrics;
    metrics.abs_residuals.reserve(points.size());
    for (const auto & p_local : points) {
      const Eigen::Vector2d p_map = transform_point(pose, p_local);
      const auto distance = g_dist_.distance_at(p_map.x(), p_map.y());
      if (!distance.has_value()) {
        continue;
      }
      metrics.abs_residuals.push_back(*distance);
      ++metrics.valid;
      if (*distance < params_.tau_wall_m) {
        ++metrics.inliers;
        metrics.inlier_residuals.push_back(*distance);
      }
    }
    if (metrics.valid > 0U) {
      metrics.inlier_ratio =
        static_cast<double>(metrics.inliers) / static_cast<double>(metrics.valid);
      metrics.median_distance = median(metrics.abs_residuals);
      metrics.inlier_median_distance = median(metrics.inlier_residuals);
    }
    return metrics;
  }

  LineAlignmentMetrics line_alignment_metrics(
    const std::vector<ScanLine> & scan_lines, const Pose2D & pose) const
  {
    LineAlignmentMetrics metrics;
    for (const auto & scan_line : scan_lines) {
      metrics.total_length += scan_line.length;
      const Eigen::Vector2d mid_local = 0.5 * (scan_line.p1 + scan_line.p2);
      const Eigen::Vector2d mid_map = transform_point(pose, mid_local);
      LineMatch match;
      if (!nearest_line(mid_map, &match)) {
        continue;
      }
      const auto & map_line = wall_lines_[static_cast<size_t>(match.index)];
      const Eigen::Vector2d scan_dir_map = rotate2d(scan_line.direction, pose.yaw);
      const double dot = std::clamp(std::abs(scan_dir_map.dot(map_line.direction)), 0.0, 1.0);
      const double angle_error = std::acos(dot);
      metrics.angle_errors.push_back(angle_error);
      ++metrics.valid;
      if (match.distance <= params_.line_alignment_max_dist_m &&
        angle_error <= params_.line_alignment_max_angle_rad)
      {
        ++metrics.inliers;
        metrics.inlier_length += scan_line.length;
      }
    }
    if (metrics.total_length > 0.0) {
      metrics.inlier_ratio = metrics.inlier_length / metrics.total_length;
    }
    metrics.median_angle_error = median(metrics.angle_errors);
    return metrics;
  }

  FreeSpaceMetrics free_space_conflict(
    const std::vector<Eigen::Vector2d> & points, const Pose2D & pose) const
  {
    FreeSpaceMetrics metrics;
    if (points.empty()) {
      return metrics;
    }
    const auto origin_cell = g_occ_.value_at(pose.x, pose.y);
    if (!origin_cell.has_value()) {
      return metrics;
    }

    const Eigen::Vector2d origin(pose.x, pose.y);
    const size_t sample_count = std::min(
      static_cast<size_t>(params_.free_space_ray_sample_count), points.size());
    const double step = g_occ_.resolution * params_.dda_step_factor;
    for (size_t i = 0U; i < sample_count; ++i) {
      const size_t index = static_cast<size_t>(
        std::floor(static_cast<double>(i) * static_cast<double>(points.size()) /
        static_cast<double>(sample_count)));
      const Eigen::Vector2d hit = transform_point(pose, points[std::min(index, points.size() - 1U)]);
      if (!g_occ_.value_at(hit.x(), hit.y()).has_value()) {
        continue;
      }
      const Eigen::Vector2d ray = hit - origin;
      const double distance = ray.norm();
      if (!std::isfinite(distance) || distance <= params_.ray_end_buffer_m || step <= 0.0) {
        continue;
      }
      const Eigen::Vector2d direction = ray / distance;
      bool conflict = false;
      bool valid = true;
      const double max_t = std::max(0.0, distance - params_.ray_end_buffer_m);
      for (double t = 0.0; t <= max_t; t += step) {
        const Eigen::Vector2d p = origin + t * direction;
        const auto cell = g_occ_.value_at(p.x(), p.y());
        if (!cell.has_value()) {
          valid = false;
          break;
        }
        if (*cell == 1U) {
          conflict = true;
          break;
        }
      }
      if (!valid) {
        continue;
      }
      ++metrics.valid;
      if (conflict) {
        ++metrics.conflicts;
      }
    }
    if (metrics.valid > 0U) {
      metrics.conflict_ratio =
        static_cast<double>(metrics.conflicts) / static_cast<double>(metrics.valid);
    }
    return metrics;
  }

  IcpStats build_icp_system(const std::vector<Eigen::Vector2d> & points, const Pose2D & pose) const
  {
    IcpStats stats;
    stats.abs_residuals.reserve(points.size());
    for (const auto & p_local : points) {
      const Eigen::Vector2d p_map = transform_point(pose, p_local);
      LineMatch match;
      if (!nearest_line(p_map, &match)) {
        continue;
      }
      const auto & line = wall_lines_[static_cast<size_t>(match.index)];
      const Eigen::Vector2d yaw_term = rotate2d(p_local, pose.yaw + kPi * 0.5);
      Eigen::RowVector3d jacobian;
      jacobian << line.normal.x(), line.normal.y(), line.normal.dot(yaw_term);
      stats.hessian.noalias() += jacobian.transpose() * jacobian;
      stats.gradient.noalias() += jacobian.transpose() * match.signed_residual;
      stats.abs_residuals.push_back(std::abs(match.signed_residual));
      ++stats.correspondences;
    }
    return stats;
  }

  IcpResult run_icp(const std::vector<Eigen::Vector2d> & points, const Pose2D & initial_pose) const
  {
    IcpResult result;
    result.pose = initial_pose;
    Pose2D pose = initial_pose;
    for (int iter = 0; iter < params_.icp_max_iterations; ++iter) {
      IcpStats stats = build_icp_system(points, pose);
      if (static_cast<int>(stats.correspondences) < params_.min_icp_inliers) {
        result.pose = pose;
        result.correspondences = stats.correspondences;
        result.failure_reason = "icp_too_few_correspondences";
        return result;
      }
      stats.hessian += Eigen::Matrix3d::Identity() * 1.0e-6;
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
      if (std::hypot(delta.x(), delta.y()) < params_.convergence_dx &&
        std::abs(delta.z()) < params_.convergence_dx)
      {
        break;
      }
    }

    IcpStats final_stats = build_icp_system(points, pose);
    result.pose = pose;
    result.correspondences = final_stats.correspondences;
    result.delta_translation = std::hypot(pose.x - initial_pose.x, pose.y - initial_pose.y);
    result.delta_yaw = std::abs(angle_delta(pose.yaw, initial_pose.yaw));
    result.residual_median = median(final_stats.abs_residuals);
    result.inlier_ratio = 0.0;
    if (!final_stats.abs_residuals.empty()) {
      const auto inliers = std::count_if(
        final_stats.abs_residuals.begin(), final_stats.abs_residuals.end(),
        [this](double residual) {return residual < params_.tau_wall_m;});
      result.inlier_ratio =
        static_cast<double>(inliers) / static_cast<double>(final_stats.abs_residuals.size());
    }
    if (static_cast<int>(final_stats.correspondences) < params_.min_icp_inliers) {
      result.failure_reason = "icp_too_few_correspondences";
      return result;
    }
    result.covariance = Eigen::Matrix3d::Identity() *
      std::max(1.0e-4, result.residual_median * result.residual_median);
    result.success = true;
    return result;
  }

  bool origin_in_any_room(const Pose2D & pose) const
  {
    if (!params_.room_containment_enabled) {
      return true;
    }
    const Eigen::Vector2d point(pose.x, pose.y);
    return std::any_of(
      rooms_.begin(), rooms_.end(),
      [&point](const Room & room) {return point_in_polygon(point, room.polygon);});
  }

  CandidateEval evaluate_candidate(
    size_t index, const HypothesisMsg & hough,
    const std::vector<Eigen::Vector2d> & wall_points,
    const std::vector<ScanLine> & scan_lines) const
  {
    CandidateEval eval;
    eval.index = index;
    eval.hough = hough;
    eval.initial_pose = Pose2D{hough.x, hough.y, normalize_angle(hough.yaw)};
    eval.refined_pose = eval.initial_pose;
    eval.origin_in_room = origin_in_any_room(eval.initial_pose);
    eval.origin_free = g_occ_.is_free(eval.initial_pose.x, eval.initial_pose.y);
    if (!eval.origin_in_room) {
      eval.reject_reason = "origin_not_in_room";
      return eval;
    }
    if (!eval.origin_free) {
      eval.reject_reason = "origin_not_free";
      return eval;
    }

    eval.wall_before = wall_metrics(wall_points, eval.initial_pose);
    if (eval.wall_before.valid == 0U) {
      eval.reject_reason = "wall_alignment_no_valid_points";
      return eval;
    }
    if (eval.wall_before.inlier_ratio < params_.min_wall_inlier_ratio) {
      eval.reject_reason = "wall_alignment_low_inlier";
      return eval;
    }

    eval.free_space = free_space_conflict(wall_points, eval.initial_pose);
    if (eval.free_space.valid == 0U) {
      eval.reject_reason = "free_space_no_valid_rays";
      return eval;
    }
    if (eval.free_space.conflict_ratio >= params_.max_free_conflict_ratio) {
      eval.reject_reason = "free_space_conflict";
      return eval;
    }

    eval.line_alignment = line_alignment_metrics(scan_lines, eval.initial_pose);
    if (eval.line_alignment.inlier_ratio < params_.min_line_alignment_ratio) {
      eval.reject_reason = "line_alignment_low_inlier";
      return eval;
    }

    eval.icp = run_icp(wall_points, eval.initial_pose);
    eval.refined_pose = eval.icp.pose;
    if (!eval.icp.success) {
      eval.reject_reason = eval.icp.failure_reason;
      return eval;
    }
    if (eval.icp.delta_translation >= params_.max_delta_translation_m) {
      eval.reject_reason = "icp_delta_translation";
      return eval;
    }
    if (eval.icp.delta_yaw >= params_.max_delta_yaw_rad) {
      eval.reject_reason = "icp_delta_yaw";
      return eval;
    }
    if (eval.icp.residual_median >= params_.max_residual_median_m) {
      eval.reject_reason = "icp_residual_median";
      return eval;
    }

    eval.wall_after = wall_metrics(wall_points, eval.refined_pose);
    const double median_norm =
      std::isfinite(eval.wall_after.inlier_median_distance) ?
      eval.wall_after.inlier_median_distance / params_.tau_wall_m : 10.0;
    eval.score =
      params_.weight_wall_inlier * eval.wall_after.inlier_ratio +
      params_.weight_line_alignment * eval.line_alignment.inlier_ratio +
      params_.weight_icp_inlier * eval.icp.inlier_ratio +
      params_.weight_free_conflict * eval.free_space.conflict_ratio +
      params_.weight_wall_dist_norm * median_norm;
    eval.passed = true;
    eval.reject_reason = "pass";
    return eval;
  }

  void verify_and_publish(const CandidateListMsg & candidates)
  {
    if (processing_) {
      return;
    }
    if (!latest_scan_) {
      RCLCPP_WARN(get_logger(), "verifier has candidates but no scan_features yet");
      return;
    }
    if (!same_stamp(latest_scan_->header.stamp, candidates.header.stamp)) {
      RCLCPP_WARN(
        get_logger(),
        "verifier skipped stale pair: scan_stamp=%d.%09u candidate_stamp=%d.%09u",
        latest_scan_->header.stamp.sec, latest_scan_->header.stamp.nanosec,
        candidates.header.stamp.sec, candidates.header.stamp.nanosec);
      return;
    }
    processing_ = true;
    const auto wall_points = sample_scan_points(*latest_scan_, params_.wall_sample_count);
    const auto scan_lines = extract_scan_lines(*latest_scan_);
    std::vector<CandidateEval> evaluations;
    evaluations.reserve(candidates.candidates.size());
    for (size_t i = 0U; i < candidates.candidates.size(); ++i) {
      evaluations.push_back(evaluate_candidate(i, candidates.candidates[i], wall_points, scan_lines));
    }
    std::vector<CandidateEval *> passed;
    for (auto & eval : evaluations) {
      if (eval.passed) {
        passed.push_back(&eval);
      }
    }
    std::sort(
      passed.begin(), passed.end(),
      [](const CandidateEval * lhs, const CandidateEval * rhs) {
        return lhs->score > rhs->score;
      });

    log_evaluations(evaluations, wall_points.size(), scan_lines.size());
    publish_status(candidates.header, evaluations, passed);
    processing_ = false;
  }

  void log_evaluations(
    const std::vector<CandidateEval> & evaluations, size_t wall_point_count,
    size_t scan_line_count) const
  {
    std::map<std::string, size_t> reject_counts;
    size_t passed_count = 0U;
    for (const auto & eval : evaluations) {
      if (eval.passed) {
        ++passed_count;
      } else {
        ++reject_counts[eval.reject_reason];
      }
    }
    std::string reject_summary;
    for (const auto & item : reject_counts) {
      if (!reject_summary.empty()) {
        reject_summary += ", ";
      }
      reject_summary += item.first + "=" + std::to_string(item.second);
    }
    if (reject_summary.empty()) {
      reject_summary = "none";
    }

    RCLCPP_INFO(
      get_logger(), "[VERIFIER] verify: candidates=%zu wall_samples=%zu scan_lines=%zu",
      evaluations.size(), wall_point_count, scan_line_count);
    RCLCPP_INFO(
      get_logger(), "[VERIFIER] summary: passed=%zu rejected=%zu reject_counts=%s",
      passed_count, evaluations.size() - passed_count, reject_summary.c_str());
    const size_t limit = std::min<size_t>(
      evaluations.size(), static_cast<size_t>(params_.diag_top_k));
    for (size_t i = 0U; i < limit; ++i) {
      const auto & eval = evaluations[i];
      RCLCPP_INFO(
        get_logger(),
        "[VERIFIER] cand[%zu]: hough=(%.2f, %.2f, %.1fdeg score=%.2f support=%u cov=%.2f) "
        "room=%s free=%s wall_inlier=%.2f wall_med=%.2f free_rays=%zu free_conflict=%.2f "
        "line_inlier=%.2f line_angle_med=%.1fdeg "
        "icp_success=%s "
        "icp_dt=%.2f icp_dyaw=%.1fdeg icp_med=%.2f icp_inlier=%.2f "
        "refined=(%.2f, %.2f, %.1fdeg) verifier_score=%.2f reject=%s",
        eval.index, eval.initial_pose.x, eval.initial_pose.y,
        eval.initial_pose.yaw * 180.0 / kPi, eval.hough.hough_score,
        eval.hough.support_count, eval.hough.support_coverage,
        eval.origin_in_room ? "true" : "false", eval.origin_free ? "true" : "false",
        eval.wall_before.inlier_ratio, eval.wall_before.median_distance,
        eval.free_space.valid, eval.free_space.conflict_ratio,
        eval.line_alignment.inlier_ratio,
        eval.line_alignment.median_angle_error * 180.0 / kPi,
        eval.icp.success ? "true" : "false", eval.icp.delta_translation,
        eval.icp.delta_yaw * 180.0 / kPi, eval.icp.residual_median,
        eval.icp.inlier_ratio, eval.refined_pose.x, eval.refined_pose.y,
        eval.refined_pose.yaw * 180.0 / kPi, eval.score, eval.reject_reason.c_str());
    }
  }

  void publish_status(
    const std_msgs::msg::Header & header,
    const std::vector<CandidateEval> & evaluations,
    const std::vector<CandidateEval *> & passed)
  {
    LocalizationStatusMsg status;
    status.header = header;
    status.header.frame_id = kMapFrame;
    status.num_candidates_passed = static_cast<uint32_t>(
      std::min<size_t>(passed.size(), std::numeric_limits<uint32_t>::max()));

    const CandidateEval * best = passed.empty() ? nullptr : passed.front();
    const CandidateEval * second = passed.size() > 1U ? passed[1] : nullptr;
    if (best == nullptr) {
      status.status = LocalizationStatusMsg::STATUS_FAILURE;
      status.failure_reason = "no_candidate_passed_verifier";
      status.confidence = 0.0F;
      fill_pose_with_covariance(Pose2D{}, Eigen::Matrix3d::Identity() * kLargeCovariance, &status.best_pose);
    } else {
      status.confidence = static_cast<float>(best->score);
      fill_pose_with_covariance(best->refined_pose, best->icp.covariance, &status.best_pose);
      if (best->score < params_.score_pass) {
        status.status = LocalizationStatusMsg::STATUS_FAILURE;
        status.failure_reason = "best_score_too_low";
      } else if (second == nullptr || second->score < params_.score_pass) {
        status.status = LocalizationStatusMsg::STATUS_SUCCESS;
        status.failure_reason = "";
      } else if ((best->score - second->score) > params_.score_margin) {
        status.status = LocalizationStatusMsg::STATUS_SUCCESS;
        status.failure_reason = "clear_winner";
      } else {
        status.status = LocalizationStatusMsg::STATUS_AMBIGUOUS;
        status.failure_reason = "multiple_close_candidates";
      }
    }

    status_pub_->publish(status);
    if (status.status == LocalizationStatusMsg::STATUS_SUCCESS && params_.publish_init_pose) {
      InitPoseMsg init_pose;
      init_pose.header = status.header;
      init_pose.pose = status.best_pose;
      init_pose_pub_->publish(init_pose);
    }

    RCLCPP_INFO(
      get_logger(),
      "[VERIFIER] result: status=%u reason=%s confidence=%.3f passed=%u total=%zu "
      "best=(%.3f, %.3f, yaw=%.2fdeg)",
      status.status, status.failure_reason.c_str(), status.confidence,
      status.num_candidates_passed, evaluations.size(), status.best_pose.pose.position.x,
      status.best_pose.pose.position.y,
      2.0 * std::atan2(status.best_pose.pose.orientation.z, status.best_pose.pose.orientation.w) *
      180.0 / kPi);
  }

  void fill_pose_with_covariance(
    const Pose2D & pose, const Eigen::Matrix3d & covariance,
    geometry_msgs::msg::PoseWithCovariance * out) const
  {
    out->pose.position.x = pose.x;
    out->pose.position.y = pose.y;
    out->pose.position.z = 0.0;
    out->pose.orientation = quaternion_from_yaw(pose.yaw);
    out->covariance.fill(0.0);
    out->covariance[0] = covariance(0, 0);
    out->covariance[1] = covariance(0, 1);
    out->covariance[5] = covariance(0, 2);
    out->covariance[6] = covariance(1, 0);
    out->covariance[7] = covariance(1, 1);
    out->covariance[11] = covariance(1, 2);
    out->covariance[30] = covariance(2, 0);
    out->covariance[31] = covariance(2, 1);
    out->covariance[35] = covariance(2, 2);
    out->covariance[14] = kLargeCovariance;
    out->covariance[21] = kLargeCovariance;
    out->covariance[28] = kLargeCovariance;
  }

  Params params_;
  OccGrid g_occ_;
  DistField g_dist_;
  std::vector<Room> rooms_;
  std::vector<WallLine> wall_lines_;
  std::unordered_map<int64_t, std::vector<int>> line_grid_;

  ScanFeaturesMsg::SharedPtr latest_scan_;
  CandidateListMsg::SharedPtr latest_candidates_;
  bool processing_{false};

  rclcpp::Publisher<LocalizationStatusMsg>::SharedPtr status_pub_;
  rclcpp::Publisher<InitPoseMsg>::SharedPtr init_pose_pub_;
  rclcpp::Subscription<ScanFeaturesMsg>::SharedPtr scan_sub_;
  rclcpp::Subscription<CandidateListMsg>::SharedPtr candidates_sub_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<VerifierNode>());
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("bim_verifier"), "fatal error: %s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
