#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "bim_msgs/msg/candidate_list.hpp"
#include "bim_msgs/msg/scan_features2_d.hpp"
#include "cnpy.h"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"

namespace fs = std::filesystem;
using json = nlohmann::json;

namespace
{
constexpr const char * kFrameId = "map_bim";
constexpr double kPi = 3.14159265358979323846;
constexpr uint8_t kOccupied = 1U;
constexpr uint64_t kHashFieldMask = (uint64_t{1} << 21U) - 1U;
constexpr size_t kHoughDiagTopBins = 12U;

using CandidateListMsg = bim_msgs::msg::CandidateList;
using ScanFeaturesMsg = bim_msgs::msg::ScanFeatures2D;

struct Params
{
  std::string bim_data_dir;
  int knn_for_triplets{};
  double min_triangle_perimeter_m{};
  double max_triangle_perimeter_m{};
  double bin_size_m{};
  std::string hash_strategy;
  int neighbor_radius{};
  double residual_threshold_m2{};
  double chirality_tolerance{};
  double dx_m{};
  double dy_m{};
  double dyaw_deg{};
  double dyaw_rad{};
  int splat_neighborhood{};
  int top_k{};
  int nms_bin_distance{};
  int min_support_count{};
  double min_coverage_m{};
  bool corner_direction_filter_enabled{};
  double corner_direction_max_error_rad{};
  int corner_direction_min_matched_vertices{};
  bool write_candidates{};
  std::string output_dir;
  int output_max_candidates{};
};

struct ScanCorner
{
  Eigen::Vector2d xy{0.0, 0.0};
  std::vector<double> incident_angles;
};

struct GOccGrid
{
  std::vector<uint8_t> data;
  size_t width{};
  size_t height{};
  double resolution{};
  Eigen::Vector2d origin{0.0, 0.0};
};

struct LMap
{
  std::vector<Eigen::Vector2d> p1;
  std::vector<Eigen::Vector2d> p2;
  std::vector<float> wall_angle;
};

struct CMap
{
  std::vector<Eigen::Vector2d> xy;
  std::vector<int32_t> incident_offsets;
  std::vector<float> incident_angles;
};

struct DMap
{
  std::vector<std::array<int32_t, 3>> triplets;
  std::vector<std::array<float, 3>> side_lengths;
  std::vector<uint64_t> hashes;
  std::unordered_map<uint64_t, std::vector<int>> hash_to_triplets;
};

struct ScanTriangle
{
  int id{};
  std::array<int, 3> indices{};
  std::array<double, 3> sorted_lengths{};
  std::array<int64_t, 3> sorted_quantized{};
  uint64_t hash{};
  Eigen::Vector2d centroid{0.0, 0.0};
};

struct ValidCandidate
{
  double x{};
  double y{};
  double yaw{};
  int scan_triangle_id{};
  Eigen::Vector2f scan_centroid{0.0F, 0.0F};
};

struct BinIndex
{
  int ix{};
  int iy{};
  int iyaw{};
};

struct BinAccumulator
{
  float total_weight = 0.0F;
  std::set<int> unique_scan_triangles;
  std::vector<Eigen::Vector2f> scan_centroids;
};

struct CandidateBuildStats
{
  size_t matched_triplets{0U};
  size_t mappings_attempted{0U};
  size_t solved_candidates{0U};
  size_t rejected_corner_direction{0U};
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

template<typename T>
std::vector<T> copy_1d_array(const cnpy::NpyArray & arr)
{
  const auto * data = arr.data<T>();
  return std::vector<T>(data, data + arr.shape[0]);
}

double normalize_angle(double yaw)
{
  while (yaw < -kPi) {
    yaw += 2.0 * kPi;
  }
  while (yaw >= kPi) {
    yaw -= 2.0 * kPi;
  }
  return yaw;
}

double angle_delta(double lhs, double rhs)
{
  return normalize_angle(lhs - rhs);
}

int positive_mod(int value, int mod)
{
  const int remainder = value % mod;
  return remainder < 0 ? remainder + mod : remainder;
}

bool nearly_equal(double lhs, double rhs, double eps)
{
  return std::abs(lhs - rhs) <= eps;
}

std::optional<int64_t> quantize_length(double length, double bin_size_m)
{
  if (!std::isfinite(length) || length < 0.0 || bin_size_m <= 0.0) {
    return std::nullopt;
  }
  const auto q = static_cast<int64_t>(std::llround(length / bin_size_m));
  if (q < 0 || static_cast<uint64_t>(q) > kHashFieldMask) {
    return std::nullopt;
  }
  return q;
}

std::optional<uint64_t> hash_side_lengths(
  const std::array<double, 3> & sorted_lengths, double bin_size_m,
  std::array<int64_t, 3> * quantized)
{
  std::array<int64_t, 3> q{};
  for (size_t i = 0; i < q.size(); ++i) {
    const auto value = quantize_length(sorted_lengths[i], bin_size_m);
    if (!value.has_value()) {
      return std::nullopt;
    }
    q[i] = *value;
  }
  if (quantized != nullptr) {
    *quantized = q;
  }
  return (static_cast<uint64_t>(q[0]) << 42U) |
         (static_cast<uint64_t>(q[1]) << 21U) |
         static_cast<uint64_t>(q[2]);
}

uint64_t make_hash(uint32_t bin_s1, uint32_t bin_s2, uint32_t bin_s3)
{
  return (static_cast<uint64_t>(bin_s1) << 42U) |
         (static_cast<uint64_t>(bin_s2) << 21U) |
         static_cast<uint64_t>(bin_s3);
}

std::vector<int> query_triplets_with_neighbors(
  uint32_t bin_s1, uint32_t bin_s2, uint32_t bin_s3, uint32_t radius,
  const std::unordered_map<uint64_t, std::vector<int>> & hash_to_triplets,
  size_t * matched_bins = nullptr)
{
  if (matched_bins != nullptr) {
    *matched_bins = 0U;
  }

  std::vector<int> out;
  out.reserve(64U);
  const int signed_radius = static_cast<int>(radius);
  for (int d1 = -signed_radius; d1 <= signed_radius; ++d1) {
    for (int d2 = -signed_radius; d2 <= signed_radius; ++d2) {
      for (int d3 = -signed_radius; d3 <= signed_radius; ++d3) {
        const int64_t nb1 = static_cast<int64_t>(bin_s1) + d1;
        const int64_t nb2 = static_cast<int64_t>(bin_s2) + d2;
        const int64_t nb3 = static_cast<int64_t>(bin_s3) + d3;
        if (nb1 < 0 || nb2 < 0 || nb3 < 0 ||
          static_cast<uint64_t>(nb1) > kHashFieldMask ||
          static_cast<uint64_t>(nb2) > kHashFieldMask ||
          static_cast<uint64_t>(nb3) > kHashFieldMask)
        {
          continue;
        }

        const uint64_t key = make_hash(
          static_cast<uint32_t>(nb1), static_cast<uint32_t>(nb2),
          static_cast<uint32_t>(nb3));
        const auto it = hash_to_triplets.find(key);
        if (it != hash_to_triplets.end()) {
          if (matched_bins != nullptr) {
            ++(*matched_bins);
          }
          out.insert(out.end(), it->second.begin(), it->second.end());
        }
      }
    }
  }
  std::sort(out.begin(), out.end());
  out.erase(std::unique(out.begin(), out.end()), out.end());
  return out;
}

std::array<double, 3> sorted_side_lengths(const std::array<Eigen::Vector2d, 3> & points)
{
  std::array<double, 3> lengths{
    (points[0] - points[1]).norm(),
    (points[0] - points[2]).norm(),
    (points[1] - points[2]).norm()};
  std::sort(lengths.begin(), lengths.end());
  return lengths;
}

std::optional<std::array<int64_t, 3>> quantized_edge_lengths(
  const std::array<Eigen::Vector2d, 3> & points, double bin_size_m)
{
  const std::array<double, 3> edge_lengths{
    (points[0] - points[1]).norm(),
    (points[0] - points[2]).norm(),
    (points[1] - points[2]).norm()};
  std::array<int64_t, 3> q{};
  for (size_t i = 0; i < q.size(); ++i) {
    const auto value = quantize_length(edge_lengths[i], bin_size_m);
    if (!value.has_value()) {
      return std::nullopt;
    }
    q[i] = *value;
  }
  return q;
}

std::vector<std::array<int, 3>> rank_assignments_from_edges(
  const std::array<int64_t, 3> & edge_quantized)
{
  std::array<int64_t, 3> sorted_q = edge_quantized;
  std::sort(sorted_q.begin(), sorted_q.end());
  if (sorted_q[0] == sorted_q[2]) {
    return {};
  }

  std::vector<std::array<int, 3>> assignments;
  std::array<int, 3> ranks{0, 1, 2};
  do {
    bool valid = true;
    for (size_t edge = 0; edge < ranks.size(); ++edge) {
      if (edge_quantized[edge] != sorted_q[static_cast<size_t>(ranks[edge])]) {
        valid = false;
        break;
      }
    }
    if (valid) {
      assignments.push_back(ranks);
    }
  } while (std::next_permutation(ranks.begin(), ranks.end()));
  return assignments;
}

std::pair<int, int> vertex_label(const std::array<int, 3> & edge_ranks, int vertex)
{
  std::pair<int, int> label;
  if (vertex == 0) {
    label = {edge_ranks[0], edge_ranks[1]};
  } else if (vertex == 1) {
    label = {edge_ranks[0], edge_ranks[2]};
  } else {
    label = {edge_ranks[1], edge_ranks[2]};
  }
  if (label.first > label.second) {
    std::swap(label.first, label.second);
  }
  return label;
}

std::vector<std::array<int, 3>> build_vertex_mappings(
  const std::array<int64_t, 3> & scan_edges, const std::array<int64_t, 3> & bim_edges)
{
  const auto scan_assignments = rank_assignments_from_edges(scan_edges);
  const auto bim_assignments = rank_assignments_from_edges(bim_edges);
  std::vector<std::array<int, 3>> mappings;

  for (const auto & scan_ranks : scan_assignments) {
    std::array<std::pair<int, int>, 3> scan_labels{
      vertex_label(scan_ranks, 0),
      vertex_label(scan_ranks, 1),
      vertex_label(scan_ranks, 2)};

    for (const auto & bim_ranks : bim_assignments) {
      std::array<std::pair<int, int>, 3> bim_labels{
        vertex_label(bim_ranks, 0),
        vertex_label(bim_ranks, 1),
        vertex_label(bim_ranks, 2)};

      std::array<int, 3> mapping{-1, -1, -1};
      bool valid = true;
      for (size_t scan_vertex = 0; scan_vertex < scan_labels.size(); ++scan_vertex) {
        int match = -1;
        for (size_t bim_vertex = 0; bim_vertex < bim_labels.size(); ++bim_vertex) {
          if (scan_labels[scan_vertex] == bim_labels[bim_vertex]) {
            if (match >= 0) {
              valid = false;
              break;
            }
            match = static_cast<int>(bim_vertex);
          }
        }
        if (!valid || match < 0) {
          valid = false;
          break;
        }
        mapping[scan_vertex] = match;
      }

      if (valid &&
        std::find(mappings.begin(), mappings.end(), mapping) == mappings.end())
      {
        mappings.push_back(mapping);
      }
    }
  }

  return mappings;
}

uint64_t pack_bin_key(const BinIndex & bin)
{
  return (static_cast<uint64_t>(static_cast<uint32_t>(bin.ix)) << 32U) |
         (static_cast<uint64_t>(static_cast<uint16_t>(bin.iy)) << 16U) |
         static_cast<uint16_t>(bin.iyaw);
}

BinIndex unpack_bin_key(uint64_t key)
{
  return BinIndex{
    static_cast<int32_t>(static_cast<uint32_t>(key >> 32U)),
    static_cast<int16_t>((key >> 16U) & 0xffffU),
    static_cast<int>(key & 0xffffU)};
}

double centroid_coverage(const std::vector<Eigen::Vector2f> & centroids)
{
  if (centroids.empty()) {
    return 0.0;
  }
  float min_x = centroids.front().x();
  float max_x = centroids.front().x();
  float min_y = centroids.front().y();
  float max_y = centroids.front().y();
  for (const auto & centroid : centroids) {
    min_x = std::min(min_x, centroid.x());
    max_x = std::max(max_x, centroid.x());
    min_y = std::min(min_y, centroid.y());
    max_y = std::max(max_y, centroid.y());
  }
  const double dx = static_cast<double>(max_x - min_x);
  const double dy = static_cast<double>(max_y - min_y);
  return std::hypot(dx, dy);
}

int yaw_bin_distance(int lhs, int rhs, int yaw_bins)
{
  const int diff = std::abs(lhs - rhs);
  return std::min(diff, yaw_bins - diff);
}

std::optional<double> optional_double(const json & value, const std::vector<std::string> & keys)
{
  for (const auto & key : keys) {
    if (value.contains(key) && value.at(key).is_number()) {
      return value.at(key).get<double>();
    }
  }
  return std::nullopt;
}

std::optional<int> optional_int(const json & value, const std::vector<std::string> & keys)
{
  for (const auto & key : keys) {
    if (value.contains(key) && value.at(key).is_number_integer()) {
      return value.at(key).get<int>();
    }
  }
  return std::nullopt;
}

void append_mismatch(std::vector<std::string> * mismatches, const std::string & text)
{
  mismatches->push_back(text);
}

std::string join_mismatches(const std::vector<std::string> & mismatches)
{
  std::string out;
  for (size_t i = 0; i < mismatches.size(); ++i) {
    if (i > 0U) {
      out += "; ";
    }
    out += mismatches[i];
  }
  return out;
}

class PoseHoughNode : public rclcpp::Node
{
public:
  PoseHoughNode()
  : rclcpp::Node("bim_pose_hough")
  {
    params_ = load_params();
    yaw_bins_ = static_cast<int>(std::llround((2.0 * kPi) / params_.dyaw_rad));
    if (yaw_bins_ <= 0) {
      throw std::runtime_error("hough.dyaw_deg must produce positive yaw bins");
    }

    load_maps();

    publisher_ = create_publisher<CandidateListMsg>(
      "/bim/init_candidates", rclcpp::QoS(1).reliable().transient_local());
    subscription_ = create_subscription<ScanFeaturesMsg>(
      "/bim/scan_features", rclcpp::QoS(1).reliable().transient_local(),
      [this](const ScanFeaturesMsg::SharedPtr msg) {
        handle_scan_features(*msg);
      });

    RCLCPP_INFO(
      get_logger(),
      "bim_pose_hough ready: data_dir=%s knn=%d perimeter=[%.2f, %.2f] "
      "hash(bin=%.3f strategy=%s neighbor_radius=%d) "
      "hough(dx=%.2f dy=%.2f dyaw=%.2fdeg) "
      "corner_direction_filter(enabled=%s max_error=%.1fdeg min_vertices=%d)",
      params_.bim_data_dir.c_str(), params_.knn_for_triplets,
      params_.min_triangle_perimeter_m, params_.max_triangle_perimeter_m,
      params_.bin_size_m, params_.hash_strategy.c_str(), params_.neighbor_radius,
      params_.dx_m, params_.dy_m, params_.dyaw_deg,
      params_.corner_direction_filter_enabled ? "true" : "false",
      params_.corner_direction_max_error_rad * 180.0 / kPi,
      params_.corner_direction_min_matched_vertices);
  }

private:
  Params load_params()
  {
    Params params;
    params.bim_data_dir = declare_parameter<std::string>(
      "data.bim_data_dir", "/home/zyj/bim_ws/bim_offline/output");

    params.knn_for_triplets = declare_parameter<int>("triangle.knn_for_triplets", 8);
    params.min_triangle_perimeter_m =
      declare_parameter<double>("triangle.min_triangle_perimeter_m", 9.0);
    params.max_triangle_perimeter_m =
      declare_parameter<double>("triangle.max_triangle_perimeter_m", 30.0);

    params.bin_size_m = declare_parameter<double>("hash.bin_size_m", 0.02);
    params.hash_strategy = declare_parameter<std::string>(
      "hash.strategy", "side_lengths_only_v1");
    params.neighbor_radius = declare_parameter<int>("hash.neighbor_radius", 0);

    params.residual_threshold_m2 =
      declare_parameter<double>("procrustes.residual_threshold_m2", 0.05);
    params.chirality_tolerance =
      declare_parameter<double>("procrustes.chirality_tolerance", 1.0e-3);

    params.dx_m = declare_parameter<double>("hough.dx_m", 0.20);
    params.dy_m = declare_parameter<double>("hough.dy_m", 0.20);
    params.dyaw_deg = declare_parameter<double>("hough.dyaw_deg", 2.0);
    params.splat_neighborhood = declare_parameter<int>("hough.splat_neighborhood", 1);

    params.top_k = declare_parameter<int>("top_k.K", 10);
    params.nms_bin_distance = declare_parameter<int>("top_k.nms_bin_distance", 2);
    params.min_support_count = declare_parameter<int>("top_k.min_support_count", 3);
    params.min_coverage_m = declare_parameter<double>("top_k.min_coverage_m", 1.0);

    params.corner_direction_filter_enabled =
      declare_parameter<bool>("corner_direction_filter.enabled", true);
    const double corner_direction_max_error_deg =
      declare_parameter<double>("corner_direction_filter.max_error_deg", 25.0);
    params.corner_direction_max_error_rad = corner_direction_max_error_deg * kPi / 180.0;
    params.corner_direction_min_matched_vertices =
      declare_parameter<int>("corner_direction_filter.min_matched_vertices", 2);

    params.write_candidates = declare_parameter<bool>("output.write_candidates", true);
    params.output_dir = declare_parameter<std::string>(
      "output.output_dir", "/home/zyj/bim_ws/outputs123/hough_init/latest");
    params.output_max_candidates = declare_parameter<int>("output.max_candidates", 50);

    params.dyaw_rad = params.dyaw_deg * kPi / 180.0;
    validate_params(params);
    return params;
  }

  void validate_params(const Params & params) const
  {
    if (params.knn_for_triplets < 1) {
      throw std::runtime_error("triangle.knn_for_triplets must be >= 1");
    }
    if (params.min_triangle_perimeter_m < 0.0 ||
      params.max_triangle_perimeter_m < params.min_triangle_perimeter_m)
    {
      throw std::runtime_error("triangle perimeter bounds are invalid");
    }
    if (params.bin_size_m <= 0.0) {
      throw std::runtime_error("hash.bin_size_m must be positive");
    }
    if (params.hash_strategy != "side_lengths_only_v1") {
      throw std::runtime_error("hash.strategy must be side_lengths_only_v1");
    }
    if (params.neighbor_radius < 0) {
      throw std::runtime_error("hash.neighbor_radius must be >= 0");
    }
    if (params.residual_threshold_m2 <= 0.0 || params.chirality_tolerance < 0.0) {
      throw std::runtime_error("procrustes parameters are invalid");
    }
    if (params.dx_m <= 0.0 || params.dy_m <= 0.0 || params.dyaw_rad <= 0.0) {
      throw std::runtime_error("hough bin sizes must be positive");
    }
    if (params.splat_neighborhood < 0) {
      throw std::runtime_error("hough.splat_neighborhood must be >= 0");
    }
    if (params.top_k < 1 || params.nms_bin_distance < 0 ||
      params.min_support_count < 0 || params.min_coverage_m < 0.0)
    {
      throw std::runtime_error("top_k parameters are invalid");
    }
    if (params.corner_direction_max_error_rad <= 0.0 ||
      params.corner_direction_min_matched_vertices < 0)
    {
      throw std::runtime_error("corner_direction_filter parameters are invalid");
    }
    if (params.output_max_candidates <= 0) {
      throw std::runtime_error("output.max_candidates must be positive");
    }
  }

  void load_maps()
  {
    const fs::path dir(params_.bim_data_dir);
    load_c_map(dir / "C_map.npz");
    load_l_map(dir / "L_map.npz");
    load_g_occ(dir / "G_occ.npy", dir / "G_occ_meta.json");
    load_d_map(dir / "D_map.npz", dir / "D_map_index.json");
  }

  void load_c_map(const fs::path & path)
  {
    const auto archive = cnpy::npz_load(path_string(path));
    const auto & xy = require_array(archive, "xy");
    const auto & corner_type = require_array(archive, "corner_type");
    const auto & offsets = require_array(archive, "incident_walls_offsets");
    const auto & walls = require_array(archive, "incident_walls");
    const auto & angles = require_array(archive, "incident_angles");

    require_shape_2d(xy, "C_map.xy", 2U, sizeof(float));
    const size_t n = xy.shape[0];
    require_shape_1d(corner_type, "C_map.corner_type", n, sizeof(uint8_t));
    require_shape_1d(offsets, "C_map.incident_walls_offsets", n + 1U, sizeof(int32_t));
    require_rank(walls, "C_map.incident_walls", 1U);
    require_word_size(walls, "C_map.incident_walls", sizeof(int32_t));
    require_rank(angles, "C_map.incident_angles", 1U);
    require_word_size(angles, "C_map.incident_angles", sizeof(float));
    if (walls.shape[0] != angles.shape[0]) {
      throw std::runtime_error("C_map incident wall/angle length mismatch");
    }

    c_map_.xy.clear();
    c_map_.incident_offsets = copy_1d_array<int32_t>(offsets);
    c_map_.incident_angles = copy_1d_array<float>(angles);
    if (c_map_.incident_offsets.empty() || c_map_.incident_offsets.front() != 0 ||
      c_map_.incident_offsets.back() != static_cast<int32_t>(angles.shape[0]))
    {
      throw std::runtime_error("C_map incident offsets are invalid");
    }
    c_map_.xy.reserve(n);
    const auto * xy_data = xy.data<float>();
    for (size_t i = 0; i < n; ++i) {
      if (c_map_.incident_offsets[i] > c_map_.incident_offsets[i + 1U]) {
        throw std::runtime_error("C_map incident offsets are not monotonic");
      }
      c_map_.xy.emplace_back(
        static_cast<double>(xy_data[i * 2U + 0U]),
        static_cast<double>(xy_data[i * 2U + 1U]));
    }
    RCLCPP_INFO(
      get_logger(), "loaded C_map: corners=%zu incident_refs=%zu", n, walls.shape[0]);
  }

  void load_l_map(const fs::path & path)
  {
    const auto archive = cnpy::npz_load(path_string(path));
    const auto & p1 = require_array(archive, "p1");
    const auto & p2 = require_array(archive, "p2");
    const auto & wall_angle = require_array(archive, "wall_angle");
    const auto & thickness = require_array(archive, "thickness");
    const auto & element_index = require_array(archive, "element_index");
    const auto & length = require_array(archive, "length");

    require_shape_2d(p1, "L_map.p1", 2U, sizeof(float));
    const size_t n = p1.shape[0];
    require_shape_2d(p2, "L_map.p2", 2U, sizeof(float));
    if (p2.shape[0] != n) {
      throw std::runtime_error("L_map.p2 row mismatch");
    }
    require_shape_1d(wall_angle, "L_map.wall_angle", n, sizeof(float));
    require_shape_1d(thickness, "L_map.thickness", n, sizeof(float));
    require_shape_1d(element_index, "L_map.element_index", n, sizeof(int32_t));
    require_shape_1d(length, "L_map.length", n, sizeof(float));

    l_map_.p1.clear();
    l_map_.p2.clear();
    l_map_.wall_angle = copy_1d_array<float>(wall_angle);
    l_map_.p1.reserve(n);
    l_map_.p2.reserve(n);
    const auto * p1_data = p1.data<float>();
    const auto * p2_data = p2.data<float>();
    for (size_t i = 0; i < n; ++i) {
      l_map_.p1.emplace_back(
        static_cast<double>(p1_data[i * 2U + 0U]),
        static_cast<double>(p1_data[i * 2U + 1U]));
      l_map_.p2.emplace_back(
        static_cast<double>(p2_data[i * 2U + 0U]),
        static_cast<double>(p2_data[i * 2U + 1U]));
    }
    RCLCPP_INFO(get_logger(), "loaded L_map: lines=%zu wall_angles=%zu", n, wall_angle.shape[0]);
  }

  void load_g_occ(const fs::path & npy_path, const fs::path & meta_path)
  {
    const auto grid = cnpy::npy_load(path_string(npy_path));
    require_rank(grid, "G_occ", 2U);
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
    if (shape[0] != grid.shape[0] || shape[1] != grid.shape[1]) {
      throw std::runtime_error("G_occ_meta shape does not match G_occ.npy");
    }

    g_occ_.height = grid.shape[0];
    g_occ_.width = grid.shape[1];
    g_occ_.resolution = meta.at("resolution").get<double>();
    g_occ_.origin = Eigen::Vector2d(origin[0], origin[1]);
    const auto * data = grid.data<uint8_t>();
    g_occ_.data.assign(data, data + g_occ_.width * g_occ_.height);

    size_t free_count = 0U;
    size_t occupied_count = 0U;
    size_t unknown_count = 0U;
    for (const auto value : g_occ_.data) {
      if (value == 0U) {
        ++free_count;
      } else if (value == kOccupied) {
        ++occupied_count;
      } else {
        ++unknown_count;
      }
    }
    RCLCPP_INFO(
      get_logger(),
      "loaded G_occ: width=%zu height=%zu resolution=%.3f origin=(%.3f, %.3f) "
      "free=%zu occupied=%zu unknown=%zu",
      g_occ_.width, g_occ_.height, g_occ_.resolution, g_occ_.origin.x(),
      g_occ_.origin.y(), free_count, occupied_count, unknown_count);
  }

  void load_d_map(const fs::path & npz_path, const fs::path & index_path)
  {
    const auto archive = cnpy::npz_load(path_string(npz_path));
    const auto & triplet = require_array(archive, "triplet");
    const auto & side_lengths = require_array(archive, "side_lengths");
    const auto & wall_angles = require_array(archive, "wall_angles");
    const auto & hashes = require_array(archive, "hash");

    require_shape_2d(triplet, "D_map.triplet", 3U, sizeof(int32_t));
    const size_t n = triplet.shape[0];
    require_shape_2d(side_lengths, "D_map.side_lengths", 3U, sizeof(float));
    require_shape_2d(wall_angles, "D_map.wall_angles", 3U, sizeof(float));
    if (side_lengths.shape[0] != n || wall_angles.shape[0] != n) {
      throw std::runtime_error("D_map descriptor row mismatch");
    }
    require_shape_1d(hashes, "D_map.hash", n, sizeof(uint64_t));

    d_map_.triplets.clear();
    d_map_.side_lengths.clear();
    d_map_.hashes.clear();
    d_map_.triplets.reserve(n);
    d_map_.side_lengths.reserve(n);
    d_map_.hashes.reserve(n);

    const auto * triplet_data = triplet.data<int32_t>();
    const auto * side_data = side_lengths.data<float>();
    const auto * hash_data = hashes.data<uint64_t>();
    for (size_t i = 0; i < n; ++i) {
      const std::array<int32_t, 3> ids{
        triplet_data[i * 3U + 0U],
        triplet_data[i * 3U + 1U],
        triplet_data[i * 3U + 2U]};
      for (const auto id : ids) {
        if (id < 0 || static_cast<size_t>(id) >= c_map_.xy.size()) {
          throw std::runtime_error("D_map.triplet references invalid C_map index");
        }
      }
      d_map_.triplets.push_back(ids);
      d_map_.side_lengths.push_back(
        {side_data[i * 3U + 0U], side_data[i * 3U + 1U], side_data[i * 3U + 2U]});
      d_map_.hashes.push_back(hash_data[i]);
    }

    const auto index = load_json(index_path);
    assert_index_matches_params(index);
    parse_hash_index(index);

    size_t total_refs = 0U;
    for (const auto & item : d_map_.hash_to_triplets) {
      total_refs += item.second.size();
      for (const int triplet_id : item.second) {
        if (triplet_id < 0 || static_cast<size_t>(triplet_id) >= d_map_.triplets.size()) {
          throw std::runtime_error("D_map_index contains invalid triplet id");
        }
      }
    }
    RCLCPP_INFO(
      get_logger(),
      "loaded D_map: triplets=%zu hash_bins=%zu total_index_refs=%zu bin_size_m=%.3f "
      "hash_strategy=%s",
      d_map_.triplets.size(), d_map_.hash_to_triplets.size(), total_refs,
      params_.bin_size_m, params_.hash_strategy.c_str());
    log_d_map_diagnostics();
  }

  void log_d_map_diagnostics() const
  {
    std::vector<double> perimeters;
    perimeters.reserve(d_map_.side_lengths.size());
    const size_t sample_count = std::min<size_t>(10U, d_map_.side_lengths.size());
    for (size_t i = 0; i < d_map_.side_lengths.size(); ++i) {
      const auto & sides = d_map_.side_lengths[i];
      const double perim =
        static_cast<double>(sides[0]) + static_cast<double>(sides[1]) +
        static_cast<double>(sides[2]);
      perimeters.push_back(perim);
      if (i < sample_count) {
        const auto b0 = quantize_length(sides[0], params_.bin_size_m).value_or(-1);
        const auto b1 = quantize_length(sides[1], params_.bin_size_m).value_or(-1);
        const auto b2 = quantize_length(sides[2], params_.bin_size_m).value_or(-1);
        RCLCPP_INFO(
          get_logger(),
          "[DIAG] D_map sample triplet[%zu]: perim=%.2f sides=(%.2f, %.2f, %.2f) "
          "bins=(%lld, %lld, %lld) hash=0x%016llx",
          i, perim, static_cast<double>(sides[0]), static_cast<double>(sides[1]),
          static_cast<double>(sides[2]), static_cast<long long>(b0),
          static_cast<long long>(b1), static_cast<long long>(b2),
          static_cast<unsigned long long>(d_map_.hashes[i]));
      }
    }

    if (!perimeters.empty()) {
      std::sort(perimeters.begin(), perimeters.end());
      const auto percentile = [&perimeters](double q) {
        const auto index = static_cast<size_t>(
          std::floor(q * static_cast<double>(perimeters.size() - 1U)));
        return perimeters[index];
      };
      RCLCPP_INFO(
        get_logger(),
        "[DIAG] D_map perim stats: min=%.2f p25=%.2f p50=%.2f p75=%.2f max=%.2f",
        perimeters.front(), percentile(0.25), percentile(0.50), percentile(0.75),
        perimeters.back());
    }
    RCLCPP_INFO(
      get_logger(), "[DIAG] D_map total hash bins occupied: %zu / unique sides",
      d_map_.hash_to_triplets.size());
  }

  void assert_index_matches_params(const json & index)
  {
    std::vector<std::string> mismatches;
    if (!index.contains("bin_size_m") || !index.at("bin_size_m").is_number()) {
      append_mismatch(&mismatches, "missing bin_size_m");
    } else if (!nearly_equal(index.at("bin_size_m").get<double>(), params_.bin_size_m, 1.0e-12)) {
      append_mismatch(&mismatches, "bin_size_m");
    }

    if (!index.contains("hash_strategy") || !index.at("hash_strategy").is_string()) {
      append_mismatch(&mismatches, "missing hash_strategy");
    } else if (index.at("hash_strategy").get<std::string>() != params_.hash_strategy) {
      append_mismatch(&mismatches, "hash_strategy");
    }

    const auto knn = optional_int(index, {"knn_for_triplets", "knn"});
    if (knn.has_value() && *knn != params_.knn_for_triplets) {
      append_mismatch(&mismatches, "knn_for_triplets");
    }
    const auto min_perim = optional_double(
      index, {"min_triangle_perimeter_m", "min_perim"});
    if (min_perim.has_value() &&
      !nearly_equal(*min_perim, params_.min_triangle_perimeter_m, 1.0e-9))
    {
      append_mismatch(&mismatches, "min_triangle_perimeter_m");
    }
    const auto max_perim = optional_double(
      index, {"max_triangle_perimeter_m", "max_perim"});
    if (max_perim.has_value() &&
      !nearly_equal(*max_perim, params_.max_triangle_perimeter_m, 1.0e-9))
    {
      append_mismatch(&mismatches, "max_triangle_perimeter_m");
    }

    if (!mismatches.empty()) {
      const std::string reason = join_mismatches(mismatches);
      RCLCPP_FATAL(
        get_logger(), "yaml mismatch with D_map_index: %s", reason.c_str());
      throw std::runtime_error("yaml mismatch with D_map_index: " + reason);
    }

    RCLCPP_INFO(
      get_logger(),
      "D_map_index assert passed: bin_size_m=%.3f hash_strategy=%s%s%s%s",
      params_.bin_size_m, params_.hash_strategy.c_str(),
      knn.has_value() ? " knn_for_triplets" : "",
      min_perim.has_value() ? " min_triangle_perimeter_m" : "",
      max_perim.has_value() ? " max_triangle_perimeter_m" : "");
  }

  void parse_hash_index(const json & index)
  {
    if (!index.contains("hash_to_triplets") || !index.at("hash_to_triplets").is_object()) {
      throw std::runtime_error("D_map_index.json missing hash_to_triplets object");
    }
    d_map_.hash_to_triplets.clear();
    d_map_.hash_to_triplets.reserve(index.at("hash_to_triplets").size());
    for (const auto & item : index.at("hash_to_triplets").items()) {
      const uint64_t hash = static_cast<uint64_t>(std::stoull(item.key()));
      if (!item.value().is_array()) {
        throw std::runtime_error("D_map_index hash bucket is not an array");
      }
      std::vector<int> triplet_ids;
      triplet_ids.reserve(item.value().size());
      for (const auto & id : item.value()) {
        triplet_ids.push_back(id.get<int>());
      }
      d_map_.hash_to_triplets.emplace(hash, std::move(triplet_ids));
    }
  }

  void handle_scan_features(const ScanFeaturesMsg & msg)
  {
    const auto scan_corners = extract_scan_corners(msg);
    const auto scan_triangles = enumerate_scan_triangles(scan_corners);
    log_scan_triangle_diagnostics(scan_triangles);
    CandidateBuildStats build_stats;
    const auto valid_candidates = build_valid_candidates(scan_corners, scan_triangles, &build_stats);
    const auto hough_map = vote_hough(valid_candidates);
    auto output = select_top_candidates(hough_map);

    output.header.stamp = msg.header.stamp;
    output.header.frame_id = kFrameId;
    publisher_->publish(output);
    write_candidate_outputs(
      output, scan_corners.size(), scan_triangles.size(), valid_candidates.size(),
      hough_map.size(), build_stats);

    RCLCPP_INFO(
      get_logger(),
      "hough query: corners=%zu scan_triangles=%zu valid_candidates=%zu hough_bins=%zu "
      "published_candidates=%zu matched_triplets=%zu mappings=%zu solved=%zu "
      "corner_dir_rejects=%zu",
      scan_corners.size(), scan_triangles.size(), valid_candidates.size(), hough_map.size(),
      output.candidates.size(), build_stats.matched_triplets, build_stats.mappings_attempted,
      build_stats.solved_candidates, build_stats.rejected_corner_direction);
    if (!output.candidates.empty()) {
      log_top_candidate(output.candidates.front());
    } else {
      RCLCPP_ERROR(
        get_logger(),
        "bim_pose_hough produced zero candidates: corners=%zu scan_triangles=%zu "
        "valid_candidates=%zu hough_bins=%zu",
        scan_corners.size(), scan_triangles.size(), valid_candidates.size(), hough_map.size());
    }
  }

  void log_scan_triangle_diagnostics(const std::vector<ScanTriangle> & scan_triangles) const
  {
    size_t in_perim_window = 0U;
    size_t hash_hits_strict = 0U;
    size_t hash_hits_neighbor = 0U;
    double matched_triplets_total = 0.0;
    double min_perim = std::numeric_limits<double>::infinity();
    double max_perim = -std::numeric_limits<double>::infinity();

    for (size_t i = 0; i < scan_triangles.size(); ++i) {
      const auto & triangle = scan_triangles[i];
      const double perim =
        triangle.sorted_lengths[0] + triangle.sorted_lengths[1] + triangle.sorted_lengths[2];
      const bool in_window =
        perim >= params_.min_triangle_perimeter_m &&
        perim <= params_.max_triangle_perimeter_m;
      const bool hash_hit_strict = d_map_.hash_to_triplets.count(triangle.hash) > 0U;
      size_t matched_bins = 0U;
      const auto matched_triplets = query_triplets_with_neighbors(
        static_cast<uint32_t>(triangle.sorted_quantized[0]),
        static_cast<uint32_t>(triangle.sorted_quantized[1]),
        static_cast<uint32_t>(triangle.sorted_quantized[2]),
        static_cast<uint32_t>(params_.neighbor_radius), d_map_.hash_to_triplets,
        &matched_bins);
      if (in_window) {
        ++in_perim_window;
      }
      if (hash_hit_strict) {
        ++hash_hits_strict;
      }
      if (!matched_triplets.empty()) {
        ++hash_hits_neighbor;
      }
      matched_triplets_total += static_cast<double>(matched_triplets.size());
      min_perim = std::min(min_perim, perim);
      max_perim = std::max(max_perim, perim);
      RCLCPP_INFO(
        get_logger(),
        "[DIAG] scan triangle[%zu]: perim=%.2f sides=(%.2f, %.2f, %.2f) "
        "bins=(%lld, %lld, %lld) hash=0x%016llx in_dmap_window=%s hash_hit=%s",
        i, perim, triangle.sorted_lengths[0], triangle.sorted_lengths[1],
        triangle.sorted_lengths[2], static_cast<long long>(triangle.sorted_quantized[0]),
        static_cast<long long>(triangle.sorted_quantized[1]),
        static_cast<long long>(triangle.sorted_quantized[2]),
        static_cast<unsigned long long>(triangle.hash), in_window ? "true" : "false",
        hash_hit_strict ? "true" : "false");
      RCLCPP_INFO(
        get_logger(),
        "[DIAG] neighbor lookup: scan_bins=(%lld, %lld, %lld) radius=%d "
        "matched_bins=%zu matched_triplets=%zu",
        static_cast<long long>(triangle.sorted_quantized[0]),
        static_cast<long long>(triangle.sorted_quantized[1]),
        static_cast<long long>(triangle.sorted_quantized[2]), params_.neighbor_radius,
        matched_bins, matched_triplets.size());
    }

    if (scan_triangles.empty()) {
      min_perim = 0.0;
      max_perim = 0.0;
    }
    const double avg_matched_triplets =
      scan_triangles.empty() ? 0.0 :
      matched_triplets_total / static_cast<double>(scan_triangles.size());
    RCLCPP_INFO(
      get_logger(),
      "[DIAG] scan summary: total=%zu in_perim_window=%zu hash_hits_strict=%zu "
      "hash_hits_neighbor=%zu avg_matched_triplets=%.1f scan_perim_range=[%.2f, %.2f]",
      scan_triangles.size(), in_perim_window, hash_hits_strict, hash_hits_neighbor,
      avg_matched_triplets, min_perim, max_perim);
  }

  std::vector<ScanCorner> extract_scan_corners(const ScanFeaturesMsg & msg) const
  {
    std::vector<ScanCorner> corners;
    corners.reserve(msg.corner_xy.size());
    for (size_t i = 0; i < msg.corner_xy.size(); ++i) {
      const auto & point = msg.corner_xy[i];
      if (std::isfinite(point.x) && std::isfinite(point.y)) {
        ScanCorner corner;
        corner.xy = Eigen::Vector2d(point.x, point.y);
        if (i + 1U < msg.incident_walls_offsets.size()) {
          const int32_t begin = msg.incident_walls_offsets[i];
          const int32_t end = msg.incident_walls_offsets[i + 1U];
          if (begin >= 0 && end >= begin &&
            static_cast<size_t>(end) <= msg.incident_angles.size())
          {
            corner.incident_angles.reserve(static_cast<size_t>(end - begin));
            for (int32_t k = begin; k < end; ++k) {
              const double angle = static_cast<double>(msg.incident_angles[static_cast<size_t>(k)]);
              if (std::isfinite(angle)) {
                corner.incident_angles.push_back(normalize_angle(angle));
              }
            }
          }
        }
        corners.push_back(std::move(corner));
      }
    }
    return corners;
  }

  std::vector<ScanTriangle> enumerate_scan_triangles(
    const std::vector<ScanCorner> & corners) const
  {
    std::set<std::array<int, 3>> triples;
    const int n = static_cast<int>(corners.size());
    if (n < 3) {
      return {};
    }

    if (n <= 8) {
      for (int a = 0; a < n - 2; ++a) {
        for (int b = a + 1; b < n - 1; ++b) {
          for (int c = b + 1; c < n; ++c) {
            triples.insert({a, b, c});
          }
        }
      }
    } else {
      const int k = std::min(params_.knn_for_triplets, n - 1);
      for (int anchor = 0; anchor < n; ++anchor) {
        std::vector<std::pair<double, int>> distances;
        distances.reserve(static_cast<size_t>(n - 1));
        for (int other = 0; other < n; ++other) {
          if (other == anchor) {
            continue;
          }
          distances.emplace_back((corners[anchor].xy - corners[other].xy).squaredNorm(), other);
        }
        std::sort(distances.begin(), distances.end());
        for (int i = 0; i < k - 1; ++i) {
          for (int j = i + 1; j < k; ++j) {
            std::array<int, 3> ids{
              anchor, distances[static_cast<size_t>(i)].second,
              distances[static_cast<size_t>(j)].second};
            std::sort(ids.begin(), ids.end());
            triples.insert(ids);
          }
        }
      }
    }

    std::vector<ScanTriangle> triangles;
    triangles.reserve(triples.size());
    int next_id = 0;
    for (const auto & ids : triples) {
      std::array<Eigen::Vector2d, 3> tri_points{
        corners[static_cast<size_t>(ids[0])].xy,
        corners[static_cast<size_t>(ids[1])].xy,
        corners[static_cast<size_t>(ids[2])].xy};
      const auto lengths = sorted_side_lengths(tri_points);
      const double perimeter = lengths[0] + lengths[1] + lengths[2];
      if (perimeter < params_.min_triangle_perimeter_m ||
        perimeter > params_.max_triangle_perimeter_m)
      {
        continue;
      }

      std::array<int64_t, 3> quantized{};
      const auto hash = hash_side_lengths(lengths, params_.bin_size_m, &quantized);
      if (!hash.has_value()) {
        continue;
      }

      ScanTriangle triangle;
      triangle.id = next_id++;
      triangle.indices = ids;
      triangle.sorted_lengths = lengths;
      triangle.sorted_quantized = quantized;
      triangle.hash = *hash;
      triangle.centroid = (tri_points[0] + tri_points[1] + tri_points[2]) / 3.0;
      triangles.push_back(triangle);
    }
    return triangles;
  }

  std::vector<ValidCandidate> build_valid_candidates(
    const std::vector<ScanCorner> & scan_corners,
    const std::vector<ScanTriangle> & scan_triangles,
    CandidateBuildStats * stats) const
  {
    std::vector<ValidCandidate> candidates;
    for (const auto & scan_triangle : scan_triangles) {
      const auto candidate_triplets = query_triplets_with_neighbors(
        static_cast<uint32_t>(scan_triangle.sorted_quantized[0]),
        static_cast<uint32_t>(scan_triangle.sorted_quantized[1]),
        static_cast<uint32_t>(scan_triangle.sorted_quantized[2]),
        static_cast<uint32_t>(params_.neighbor_radius), d_map_.hash_to_triplets);
      if (stats != nullptr) {
        stats->matched_triplets += candidate_triplets.size();
      }

      const std::array<Eigen::Vector2d, 3> scan_local{
        scan_corners[static_cast<size_t>(scan_triangle.indices[0])].xy,
        scan_corners[static_cast<size_t>(scan_triangle.indices[1])].xy,
        scan_corners[static_cast<size_t>(scan_triangle.indices[2])].xy};
      const auto scan_edges = quantized_edge_lengths(scan_local, params_.bin_size_m);
      if (!scan_edges.has_value()) {
        continue;
      }

      for (const int bim_triplet_id : candidate_triplets) {
        const auto & bim_ids = d_map_.triplets[static_cast<size_t>(bim_triplet_id)];
        const std::array<Eigen::Vector2d, 3> bim_local{
          c_map_.xy[static_cast<size_t>(bim_ids[0])],
          c_map_.xy[static_cast<size_t>(bim_ids[1])],
          c_map_.xy[static_cast<size_t>(bim_ids[2])]};
        const auto bim_edges = quantized_edge_lengths(bim_local, params_.bin_size_m);
        if (!bim_edges.has_value()) {
          continue;
        }

        const auto mappings = build_vertex_mappings(*scan_edges, *bim_edges);
        for (const auto & mapping : mappings) {
          if (stats != nullptr) {
            ++stats->mappings_attempted;
          }
          const auto candidate = solve_candidate(scan_local, bim_local, mapping, scan_triangle);
          if (candidate.has_value()) {
            if (stats != nullptr) {
              ++stats->solved_candidates;
            }
            if (!corner_direction_consistent(scan_corners, scan_triangle, bim_ids, mapping, *candidate)) {
              if (stats != nullptr) {
                ++stats->rejected_corner_direction;
              }
              continue;
            }
            candidates.push_back(*candidate);
          }
        }
      }
    }
    return candidates;
  }

  bool corner_direction_consistent(
    const std::vector<ScanCorner> & scan_corners,
    const ScanTriangle & scan_triangle,
    const std::array<int32_t, 3> & bim_ids,
    const std::array<int, 3> & mapping,
    const ValidCandidate & candidate) const
  {
    if (!params_.corner_direction_filter_enabled) {
      return true;
    }

    int valid_vertices = 0;
    int matched_vertices = 0;
    for (int scan_vertex = 0; scan_vertex < 3; ++scan_vertex) {
      const int scan_corner_id = scan_triangle.indices[static_cast<size_t>(scan_vertex)];
      if (scan_corner_id < 0 || static_cast<size_t>(scan_corner_id) >= scan_corners.size()) {
        continue;
      }
      const int mapped_bim_vertex = mapping[static_cast<size_t>(scan_vertex)];
      if (mapped_bim_vertex < 0 || mapped_bim_vertex >= 3) {
        continue;
      }
      const int32_t bim_corner_id = bim_ids[static_cast<size_t>(mapped_bim_vertex)];
      if (bim_corner_id < 0 ||
        static_cast<size_t>(bim_corner_id + 1) >= c_map_.incident_offsets.size())
      {
        continue;
      }

      const auto & scan_angles = scan_corners[static_cast<size_t>(scan_corner_id)].incident_angles;
      const int32_t begin = c_map_.incident_offsets[static_cast<size_t>(bim_corner_id)];
      const int32_t end = c_map_.incident_offsets[static_cast<size_t>(bim_corner_id + 1)];
      if (scan_angles.empty() || begin < 0 || end <= begin ||
        static_cast<size_t>(end) > c_map_.incident_angles.size())
      {
        continue;
      }

      ++valid_vertices;
      bool matched = false;
      for (const double scan_angle : scan_angles) {
        const double scan_angle_map = normalize_angle(scan_angle + candidate.yaw);
        for (int32_t idx = begin; idx < end; ++idx) {
          const double bim_angle =
            normalize_angle(static_cast<double>(c_map_.incident_angles[static_cast<size_t>(idx)]));
          if (std::abs(angle_delta(scan_angle_map, bim_angle)) <=
            params_.corner_direction_max_error_rad)
          {
            matched = true;
            break;
          }
        }
        if (matched) {
          break;
        }
      }
      if (matched) {
        ++matched_vertices;
      }
    }

    if (valid_vertices == 0) {
      return true;
    }
    const int required =
      std::min(params_.corner_direction_min_matched_vertices, valid_vertices);
    return matched_vertices >= required;
  }

  std::optional<ValidCandidate> solve_candidate(
    const std::array<Eigen::Vector2d, 3> & scan_points,
    const std::array<Eigen::Vector2d, 3> & bim_points,
    const std::array<int, 3> & mapping,
    const ScanTriangle & scan_triangle) const
  {
    Eigen::Matrix<double, 2, 3> scan_mat;
    Eigen::Matrix<double, 2, 3> bim_mat;
    for (int i = 0; i < 3; ++i) {
      scan_mat.col(i) = scan_points[static_cast<size_t>(i)];
      bim_mat.col(i) = bim_points[static_cast<size_t>(mapping[static_cast<size_t>(i)])];
    }

    const Eigen::Matrix3d transform = Eigen::umeyama(scan_mat, bim_mat, false);
    const Eigen::Matrix2d rotation = transform.block<2, 2>(0, 0);
    const double det = rotation.determinant();
    if (std::abs(det - 1.0) > params_.chirality_tolerance) {
      return std::nullopt;
    }

    double residual = 0.0;
    for (int i = 0; i < 3; ++i) {
      const Eigen::Vector2d projected =
        rotation * scan_mat.col(i) + transform.block<2, 1>(0, 2);
      residual += (bim_mat.col(i) - projected).squaredNorm();
    }
    residual /= 3.0;
    if (residual >= params_.residual_threshold_m2) {
      return std::nullopt;
    }

    const double x = transform(0, 2);
    const double y = transform(1, 2);
    if (!is_pose_in_map_domain(x, y)) {
      return std::nullopt;
    }

    ValidCandidate candidate;
    candidate.x = x;
    candidate.y = y;
    candidate.yaw = normalize_angle(std::atan2(rotation(1, 0), rotation(0, 0)));
    candidate.scan_triangle_id = scan_triangle.id;
    candidate.scan_centroid = scan_triangle.centroid.cast<float>();
    return candidate;
  }

  bool is_pose_in_map_domain(double x, double y) const
  {
    if (!std::isfinite(x) || !std::isfinite(y) || g_occ_.resolution <= 0.0) {
      return false;
    }
    const int col = static_cast<int>(std::llround((x - g_occ_.origin.x()) / g_occ_.resolution));
    const int row = static_cast<int>(std::llround((y - g_occ_.origin.y()) / g_occ_.resolution));
    if (row < 0 || col < 0 ||
      row >= static_cast<int>(g_occ_.height) || col >= static_cast<int>(g_occ_.width))
    {
      return false;
    }
    const size_t index = static_cast<size_t>(row) * g_occ_.width + static_cast<size_t>(col);
    return g_occ_.data[index] != kOccupied;
  }

  std::unordered_map<uint64_t, BinAccumulator> vote_hough(
    const std::vector<ValidCandidate> & candidates) const
  {
    std::unordered_map<uint64_t, BinAccumulator> hough_map;
    hough_map.reserve(candidates.size() * 27U);
    for (const auto & candidate : candidates) {
      for (int ox = -params_.splat_neighborhood; ox <= params_.splat_neighborhood; ++ox) {
        for (int oy = -params_.splat_neighborhood; oy <= params_.splat_neighborhood; ++oy) {
          for (int oyaw = -params_.splat_neighborhood; oyaw <= params_.splat_neighborhood;
            ++oyaw)
          {
            const BinIndex bin{
              static_cast<int>(std::llround(
                (candidate.x + static_cast<double>(ox) * params_.dx_m) / params_.dx_m)),
              static_cast<int>(std::llround(
                (candidate.y + static_cast<double>(oy) * params_.dy_m) / params_.dy_m)),
              positive_mod(
                static_cast<int>(std::llround(
                  (candidate.yaw + static_cast<double>(oyaw) * params_.dyaw_rad) /
                  params_.dyaw_rad)),
                yaw_bins_)};
            const double distance2 =
              static_cast<double>(ox * ox + oy * oy + oyaw * oyaw);
            const float weight = static_cast<float>(std::exp(-distance2 / 2.0));
            auto & accumulator = hough_map[pack_bin_key(bin)];
            accumulator.total_weight += weight;
            accumulator.unique_scan_triangles.insert(candidate.scan_triangle_id);
            accumulator.scan_centroids.push_back(candidate.scan_centroid);
          }
        }
      }
    }
    return hough_map;
  }

  CandidateListMsg select_top_candidates(
    const std::unordered_map<uint64_t, BinAccumulator> & hough_map) const
  {
    std::vector<std::pair<uint64_t, const BinAccumulator *>> bins;
    bins.reserve(hough_map.size());
    for (const auto & item : hough_map) {
      bins.emplace_back(item.first, &item.second);
    }
    std::sort(
      bins.begin(), bins.end(),
      [](const auto & lhs, const auto & rhs) {
        return lhs.second->total_weight > rhs.second->total_weight;
      });

    CandidateListMsg msg;
    std::vector<BinIndex> selected_bins;
    selected_bins.reserve(static_cast<size_t>(params_.top_k));
    size_t diag_rank = 0U;
    for (const auto & item : bins) {
      const BinIndex bin = unpack_bin_key(item.first);
      const bool nms_pass = passes_nms(bin, selected_bins);
      const auto & accumulator = *item.second;
      const int support_count =
        static_cast<int>(accumulator.unique_scan_triangles.size());
      const double coverage = centroid_coverage(accumulator.scan_centroids);
      const bool support_ok = support_count >= params_.min_support_count;
      const bool coverage_ok = coverage >= params_.min_coverage_m;

      const char * reject_reason = "pass";
      if (!nms_pass) {
        reject_reason = "nms";
      } else if (!support_ok && !coverage_ok) {
        reject_reason = "support+coverage";
      } else if (!support_ok) {
        reject_reason = "support";
      } else if (!coverage_ok) {
        reject_reason = "coverage";
      }

      if (diag_rank < kHoughDiagTopBins) {
        RCLCPP_INFO(
          get_logger(),
          "[DIAG] hough top bin[%zu]: score=%.2f support=%d coverage=%.2f "
          "bin=(%d, %d, %d) nms_pass=%s reject=%s",
          diag_rank, accumulator.total_weight, support_count, coverage, bin.ix, bin.iy,
          bin.iyaw, nms_pass ? "true" : "false", reject_reason);
      }
      ++diag_rank;

      if (!nms_pass) {
        continue;
      }

      if (!support_ok || !coverage_ok) {
        continue;
      }

      bim_msgs::msg::Pose2DHypothesis candidate;
      candidate.x = static_cast<double>(bin.ix) * params_.dx_m;
      candidate.y = static_cast<double>(bin.iy) * params_.dy_m;
      candidate.yaw = normalize_angle(static_cast<double>(bin.iyaw) * params_.dyaw_rad);
      candidate.hough_score = accumulator.total_weight;
      candidate.support_count =
        static_cast<uint32_t>(support_count);
      candidate.support_coverage = static_cast<float>(coverage);
      candidate.bin_ix = bin.ix;
      candidate.bin_iy = bin.iy;
      candidate.bin_iyaw = bin.iyaw;
      msg.candidates.push_back(candidate);
      selected_bins.push_back(bin);
      if (static_cast<int>(msg.candidates.size()) >= params_.top_k) {
        break;
      }
    }
    return msg;
  }

  bool passes_nms(const BinIndex & candidate, const std::vector<BinIndex> & selected) const
  {
    for (const auto & existing : selected) {
      const int dx = std::abs(candidate.ix - existing.ix);
      const int dy = std::abs(candidate.iy - existing.iy);
      const int dyaw = yaw_bin_distance(candidate.iyaw, existing.iyaw, yaw_bins_);
      const int distance = std::max({dx, dy, dyaw});
      if (distance <= params_.nms_bin_distance) {
        return false;
      }
    }
    return true;
  }

  void log_top_candidate(const bim_msgs::msg::Pose2DHypothesis & candidate) const
  {
    RCLCPP_INFO(
      get_logger(),
      "[bim_pose_hough] TOP-1 init_pose: x=%.6f y=%.6f yaw_rad=%.6f "
      "(yaw_deg=%.2f) hough_score=%.2f support_count=%u coverage=%.2fm "
      "bin=(%d, %d, %d)",
      candidate.x, candidate.y, candidate.yaw, candidate.yaw * 180.0 / kPi,
      candidate.hough_score, candidate.support_count, candidate.support_coverage,
      candidate.bin_ix, candidate.bin_iy, candidate.bin_iyaw);
  }

  void write_candidate_outputs(
    const CandidateListMsg & output, size_t scan_corners, size_t scan_triangles,
    size_t valid_candidates, size_t hough_bins, const CandidateBuildStats & build_stats) const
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
          get_logger(), "failed to open hough candidate csv for writing: %s",
          csv_path.string().c_str());
        return;
      }

      csv << std::fixed << std::setprecision(6);
      csv
        << "rank,x,y,yaw_rad,yaw_deg,hough_score,support_count,support_coverage,"
        << "bin_ix,bin_iy,bin_iyaw\n";
      const size_t limit = std::min(
        output.candidates.size(), static_cast<size_t>(params_.output_max_candidates));
      for (size_t i = 0U; i < limit; ++i) {
        const auto & candidate = output.candidates[i];
        csv
          << (i + 1U) << ','
          << candidate.x << ','
          << candidate.y << ','
          << candidate.yaw << ','
          << candidate.yaw * 180.0 / kPi << ','
          << candidate.hough_score << ','
          << candidate.support_count << ','
          << candidate.support_coverage << ','
          << candidate.bin_ix << ','
          << candidate.bin_iy << ','
          << candidate.bin_iyaw << '\n';
      }

      const fs::path summary_path = dir / "summary.yaml";
      std::ofstream summary(summary_path);
      if (summary) {
        summary << std::fixed << std::setprecision(6);
        summary << "success: " << (!output.candidates.empty() ? "true" : "false") << "\n";
        summary << "reason: \"" << (output.candidates.empty() ? "no_hough_candidates" : "") <<
          "\"\n";
        summary << "num_candidates: " << output.candidates.size() << "\n";
        summary << "num_candidates_written: " << limit << "\n";
        summary << "scan_corners: " << scan_corners << "\n";
        summary << "scan_triangles: " << scan_triangles << "\n";
        summary << "valid_candidates: " << valid_candidates << "\n";
        summary << "hough_bins: " << hough_bins << "\n";
        summary << "matched_triplets: " << build_stats.matched_triplets << "\n";
        summary << "mappings_attempted: " << build_stats.mappings_attempted << "\n";
        summary << "solved_candidates: " << build_stats.solved_candidates << "\n";
        summary << "corner_dir_rejects: " << build_stats.rejected_corner_direction << "\n";
        if (!output.candidates.empty()) {
          const auto & best = output.candidates.front();
          summary << "best:\n";
          summary << "  x: " << best.x << "\n";
          summary << "  y: " << best.y << "\n";
          summary << "  yaw_rad: " << best.yaw << "\n";
          summary << "  yaw_deg: " << best.yaw * 180.0 / kPi << "\n";
          summary << "  hough_score: " << best.hough_score << "\n";
          summary << "  support_count: " << best.support_count << "\n";
          summary << "  support_coverage: " << best.support_coverage << "\n";
          summary << "  bin_ix: " << best.bin_ix << "\n";
          summary << "  bin_iy: " << best.bin_iy << "\n";
          summary << "  bin_iyaw: " << best.bin_iyaw << "\n";
        }
      }

      RCLCPP_INFO(
        get_logger(), "wrote hough candidates: %s", csv_path.string().c_str());
    } catch (const std::exception & ex) {
      RCLCPP_WARN(get_logger(), "failed to write hough candidate outputs: %s", ex.what());
    }
  }

  Params params_;
  int yaw_bins_{180};
  GOccGrid g_occ_;
  LMap l_map_;
  CMap c_map_;
  DMap d_map_;
  rclcpp::Publisher<CandidateListMsg>::SharedPtr publisher_;
  rclcpp::Subscription<ScanFeaturesMsg>::SharedPtr subscription_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<PoseHoughNode>());
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("bim_pose_hough"), "%s", ex.what());
    rclcpp::shutdown();
    return -1;
  }
  rclcpp::shutdown();
  return 0;
}
