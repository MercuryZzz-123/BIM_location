#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "bim_msgs/msg/scan_features2_d.hpp"
#include "bim_msgs/srv/scan_features_control.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

namespace
{
constexpr const char * kFrameId = "base_link";
constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kEps = 1.0e-9;

using ScanFeaturesMsg = bim_msgs::msg::ScanFeatures2D;
using ControlSrv = bim_msgs::srv::ScanFeaturesControl;

struct Params
{
  int min_frames_for_first_try{};
  double retry_interval_s{};
  double max_window_seconds{};
  std::string mode;

  double z_floor_m{};
  double z_ceiling_m{};
  double max_range_m{};
  double voxel_size_m{};

  double resolution_2d_m{};
  int min_points_per_cell{};

  int vote_threshold{};
  double min_line_length_m{};
  double max_line_gap_m{};

  double merge_angle_deg{};
  double merge_dist_m{};
  double merge_endpoint_gap_m{};

  double corner_merge_eps_m{};
  double endpoint_extension_m{};
  bool intersection_within_segment{};
  bool use_endpoints{};
};

struct Segment
{
  Eigen::Vector2d p1{0.0, 0.0};
  Eigen::Vector2d p2{0.0, 0.0};
  double angle{0.0};
  double length{0.0};
};

struct Raster
{
  cv::Mat i_scan;
  cv::Mat image;
  double origin_x{0.0};
  double origin_y{0.0};
  double resolution{0.0};
};

struct Candidate
{
  Eigen::Vector2d xy{0.0, 0.0};
  int wall_id{0};
};

struct CornerSet
{
  std::vector<Eigen::Vector2d> xy;
  std::vector<std::vector<int>> walls_per_corner;
  std::vector<std::vector<double>> angles_per_corner;
};

struct ProcessResult
{
  bool success{false};
  std::string message;
  ScanFeaturesMsg msg;
};

struct CellKey
{
  int64_t ix{};
  int64_t iy{};

  bool operator==(const CellKey & other) const
  {
    return ix == other.ix && iy == other.iy;
  }
};

struct CellKeyHash
{
  size_t operator()(const CellKey & key) const
  {
    const auto h1 = std::hash<int64_t>{}(key.ix);
    const auto h2 = std::hash<int64_t>{}(key.iy);
    return h1 ^ (h2 << 1U);
  }
};

double normalize_axis_angle(double angle)
{
  angle = std::fmod(angle, kPi);
  if (angle < 0.0) {
    angle += kPi;
  }
  if (angle >= kPi) {
    angle -= kPi;
  }
  return angle;
}

double angle_diff_axis(double a, double b)
{
  const double diff = std::abs(normalize_axis_angle(a) - normalize_axis_angle(b));
  return std::min(diff, kPi - diff);
}

Eigen::Vector2d unit_from_angle(double angle)
{
  return Eigen::Vector2d(std::cos(angle), std::sin(angle));
}

Segment make_segment(Eigen::Vector2d p1, Eigen::Vector2d p2)
{
  Segment segment;
  const Eigen::Vector2d delta = p2 - p1;
  segment.length = delta.norm();
  if (segment.length <= kEps) {
    segment.p1 = p1;
    segment.p2 = p2;
    return segment;
  }

  segment.angle = normalize_axis_angle(std::atan2(delta.y(), delta.x()));
  const Eigen::Vector2d direction = unit_from_angle(segment.angle);
  if ((p2 - p1).dot(direction) < 0.0) {
    std::swap(p1, p2);
  }
  segment.p1 = p1;
  segment.p2 = p2;
  return segment;
}

geometry_msgs::msg::Point make_point(double x, double y)
{
  geometry_msgs::msg::Point point;
  point.x = x;
  point.y = y;
  point.z = 0.0;
  return point;
}

double point_line_distance(const Eigen::Vector2d & point, const Segment & line)
{
  const Eigen::Vector2d direction = unit_from_angle(line.angle);
  const Eigen::Vector2d normal(-direction.y(), direction.x());
  return std::abs((point - line.p1).dot(normal));
}

double segment_offset(const Segment & segment)
{
  const Eigen::Vector2d direction = unit_from_angle(segment.angle);
  const Eigen::Vector2d normal(-direction.y(), direction.x());
  return normal.dot((segment.p1 + segment.p2) * 0.5);
}

bool intervals_mergeable(
  const Segment & a, const Segment & b, double angle, double max_gap)
{
  const Eigen::Vector2d direction = unit_from_angle(angle);
  const std::array<double, 2> interval_a = {
    std::min(a.p1.dot(direction), a.p2.dot(direction)),
    std::max(a.p1.dot(direction), a.p2.dot(direction))};
  const std::array<double, 2> interval_b = {
    std::min(b.p1.dot(direction), b.p2.dot(direction)),
    std::max(b.p1.dot(direction), b.p2.dot(direction))};

  if (interval_a[1] >= interval_b[0] && interval_b[1] >= interval_a[0]) {
    return true;
  }
  const double gap = std::max(interval_b[0] - interval_a[1], interval_a[0] - interval_b[1]);
  return gap <= max_gap;
}

double weighted_axis_angle(const Segment & a, const Segment & b)
{
  const double x =
    a.length * std::cos(2.0 * a.angle) + b.length * std::cos(2.0 * b.angle);
  const double y =
    a.length * std::sin(2.0 * a.angle) + b.length * std::sin(2.0 * b.angle);
  return normalize_axis_angle(0.5 * std::atan2(y, x));
}

bool can_merge_segments(const Segment & a, const Segment & b, const Params & params)
{
  const double angle = weighted_axis_angle(a, b);
  const double max_angle = params.merge_angle_deg * kPi / 180.0;
  if (angle_diff_axis(a.angle, b.angle) >= max_angle) {
    return false;
  }

  const Eigen::Vector2d mid_a = (a.p1 + a.p2) * 0.5;
  const Eigen::Vector2d mid_b = (b.p1 + b.p2) * 0.5;
  if (point_line_distance(mid_a, b) >= params.merge_dist_m) {
    return false;
  }
  if (point_line_distance(mid_b, a) >= params.merge_dist_m) {
    return false;
  }

  return intervals_mergeable(a, b, angle, params.merge_endpoint_gap_m);
}

Segment merge_segments(const Segment & a, const Segment & b)
{
  const double angle = weighted_axis_angle(a, b);
  const Eigen::Vector2d direction = unit_from_angle(angle);
  const Eigen::Vector2d normal(-direction.y(), direction.x());
  const double total_length = std::max(a.length + b.length, kEps);
  const Eigen::Vector2d mid_a = (a.p1 + a.p2) * 0.5;
  const Eigen::Vector2d mid_b = (b.p1 + b.p2) * 0.5;
  const double offset =
    (a.length * normal.dot(mid_a) + b.length * normal.dot(mid_b)) / total_length;

  const std::array<Eigen::Vector2d, 4> points = {a.p1, a.p2, b.p1, b.p2};
  double min_t = std::numeric_limits<double>::infinity();
  double max_t = -std::numeric_limits<double>::infinity();
  for (const auto & point : points) {
    const double t = point.dot(direction);
    min_t = std::min(min_t, t);
    max_t = std::max(max_t, t);
  }

  return make_segment(direction * min_t + normal * offset, direction * max_t + normal * offset);
}

std::vector<Segment> merge_line_segments(std::vector<Segment> segments, const Params & params)
{
  segments.erase(
    std::remove_if(
      segments.begin(), segments.end(), [](const Segment & segment) {
        return segment.length <= kEps;
      }),
    segments.end());

  bool changed = true;
  while (changed) {
    changed = false;
    std::sort(
      segments.begin(), segments.end(), [](const Segment & a, const Segment & b) {
        const double diff = angle_diff_axis(a.angle, b.angle);
        if (diff > 1.0e-6) {
          return a.angle < b.angle;
        }
        return segment_offset(a) < segment_offset(b);
      });

    for (size_t i = 0; i + 1U < segments.size(); ++i) {
      if (!can_merge_segments(segments[i], segments[i + 1U], params)) {
        continue;
      }
      segments[i] = merge_segments(segments[i], segments[i + 1U]);
      segments.erase(segments.begin() + static_cast<std::ptrdiff_t>(i + 1U));
      changed = true;
      break;
    }
  }
  return segments;
}

std::optional<Raster> rasterize_cloud(
  const pcl::PointCloud<pcl::PointXYZ> & cloud, const Params & params)
{
  if (cloud.empty()) {
    return std::nullopt;
  }

  double min_x = std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
  for (const auto & point : cloud.points) {
    min_x = std::min(min_x, static_cast<double>(point.x));
    min_y = std::min(min_y, static_cast<double>(point.y));
    max_x = std::max(max_x, static_cast<double>(point.x));
    max_y = std::max(max_y, static_cast<double>(point.y));
  }

  const double resolution = params.resolution_2d_m;
  const double origin_x = min_x - resolution;
  const double origin_y = min_y - resolution;
  const int width = static_cast<int>(std::ceil((max_x - min_x) / resolution)) + 3;
  const int height = static_cast<int>(std::ceil((max_y - min_y) / resolution)) + 3;
  if (width <= 0 || height <= 0) {
    return std::nullopt;
  }

  std::vector<int> counts(static_cast<size_t>(width) * static_cast<size_t>(height), 0);
  for (const auto & point : cloud.points) {
    const int col = static_cast<int>(std::floor((static_cast<double>(point.x) - origin_x) / resolution));
    const int row = static_cast<int>(std::floor((static_cast<double>(point.y) - origin_y) / resolution));
    if (row < 0 || row >= height || col < 0 || col >= width) {
      continue;
    }
    ++counts[static_cast<size_t>(row) * static_cast<size_t>(width) + static_cast<size_t>(col)];
  }

  cv::Mat image = cv::Mat::zeros(height, width, CV_8UC1);
  for (int row = 0; row < height; ++row) {
    auto * out = image.ptr<uint8_t>(row);
    for (int col = 0; col < width; ++col) {
      const size_t idx = static_cast<size_t>(row) * static_cast<size_t>(width) + static_cast<size_t>(col);
      if (counts[idx] >= params.min_points_per_cell) {
        out[col] = 255U;
      }
    }
  }

  cv::Mat clean;
  const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
  cv::morphologyEx(image, clean, cv::MORPH_CLOSE, kernel, cv::Point(-1, -1), 1);
  return Raster{image, clean, origin_x, origin_y, resolution};
}

Eigen::Vector2d pixel_to_xy(const Raster & raster, int col, int row)
{
  return Eigen::Vector2d(
    raster.origin_x + (static_cast<double>(col) + 0.5) * raster.resolution,
    raster.origin_y + (static_cast<double>(row) + 0.5) * raster.resolution);
}

cv::Point xy_to_pixel(const Raster & raster, const Eigen::Vector2d & xy)
{
  const int col = static_cast<int>(std::lround((xy.x() - raster.origin_x) / raster.resolution - 0.5));
  const int row = static_cast<int>(std::lround((xy.y() - raster.origin_y) / raster.resolution - 0.5));
  return cv::Point(col, row);
}

void save_segments_debug_image(
  const Raster & raster, const std::vector<Segment> & segments, const cv::Scalar & color,
  const std::string & path)
{
  cv::Mat overlay;
  cv::cvtColor(raster.image, overlay, cv::COLOR_GRAY2BGR);
  for (const auto & segment : segments) {
    cv::line(
      overlay, xy_to_pixel(raster, segment.p1), xy_to_pixel(raster, segment.p2), color, 1,
      cv::LINE_AA);
  }
  cv::imwrite(path, overlay);
}

std::vector<Segment> hough_segments(const Raster & raster, const Params & params)
{
  std::vector<cv::Vec4i> raw_lines;
  const double min_len_px = std::max(1.0, params.min_line_length_m / params.resolution_2d_m);
  const double max_gap_px = std::max(0.0, params.max_line_gap_m / params.resolution_2d_m);
  cv::HoughLinesP(
    raster.image, raw_lines, 1.0, kPi / 180.0, params.vote_threshold, min_len_px, max_gap_px);

  std::vector<Segment> segments;
  segments.reserve(raw_lines.size());
  for (const auto & line : raw_lines) {
    Segment segment = make_segment(
      pixel_to_xy(raster, line[0], line[1]),
      pixel_to_xy(raster, line[2], line[3]));
    if (segment.length > kEps) {
      segments.push_back(segment);
    }
  }
  return segments;
}

size_t count_raw_intersections(const std::vector<Segment> & segments, const Params & params);

struct Intersection
{
  Eigen::Vector2d xy{0.0, 0.0};
  double t_a{0.0};
  double t_b{0.0};
};

std::optional<Intersection> segment_intersection(
  const Segment & a, const Segment & b, bool within_segment, double tol_a, double tol_b)
{
  const Eigen::Vector2d d_a = a.p2 - a.p1;
  const Eigen::Vector2d d_b = b.p2 - b.p1;
  const double cross = d_a.x() * d_b.y() - d_a.y() * d_b.x();
  if (std::abs(cross) < kEps) {
    return std::nullopt;
  }

  const Eigen::Vector2d diff = b.p1 - a.p1;
  const double t_a = (diff.x() * d_b.y() - diff.y() * d_b.x()) / cross;
  const double t_b = (diff.x() * d_a.y() - diff.y() * d_a.x()) / cross;

  if (within_segment) {
    if (t_a < -tol_a || t_a > 1.0 + tol_a) {
      return std::nullopt;
    }
    if (t_b < -tol_b || t_b > 1.0 + tol_b) {
      return std::nullopt;
    }
  }

  return Intersection{a.p1 + t_a * d_a, t_a, t_b};
}

size_t count_raw_intersections(const std::vector<Segment> & segments, const Params & params)
{
  size_t count = 0U;
  for (size_t i = 0; i < segments.size(); ++i) {
    for (size_t j = i + 1U; j < segments.size(); ++j) {
      const double tol_i = params.endpoint_extension_m / std::max(segments[i].length, kEps);
      const double tol_j = params.endpoint_extension_m / std::max(segments[j].length, kEps);
      const auto res = segment_intersection(
        segments[i], segments[j], params.intersection_within_segment, tol_i, tol_j);
      if (res.has_value()) {
        ++count;
      }
    }
  }
  return count;
}

std::vector<Candidate> gather_corner_candidates(
  const std::vector<Segment> & segments, const Params & params)
{
  std::vector<Candidate> candidates;
  candidates.reserve(segments.size() * 2U);
  if (params.use_endpoints) {
    for (size_t wall_id = 0; wall_id < segments.size(); ++wall_id) {
      const int wall = static_cast<int>(wall_id);
      candidates.push_back(Candidate{segments[wall_id].p1, wall});
      candidates.push_back(Candidate{segments[wall_id].p2, wall});
    }
  }

  for (size_t i = 0; i < segments.size(); ++i) {
    for (size_t j = i + 1U; j < segments.size(); ++j) {
      const double tol_i = params.endpoint_extension_m / std::max(segments[i].length, kEps);
      const double tol_j = params.endpoint_extension_m / std::max(segments[j].length, kEps);
      const auto res = segment_intersection(
        segments[i], segments[j], params.intersection_within_segment, tol_i, tol_j);
      if (!res.has_value()) {
        continue;
      }
      candidates.push_back(Candidate{res->xy, static_cast<int>(i)});
      candidates.push_back(Candidate{res->xy, static_cast<int>(j)});
    }
  }
  return candidates;
}

std::vector<std::vector<int>> merge_candidate_indices(
  const std::vector<Candidate> & candidates, double eps)
{
  std::vector<int> parent(candidates.size());
  for (size_t i = 0; i < parent.size(); ++i) {
    parent[i] = static_cast<int>(i);
  }

  auto find_root = [&parent](int x) {
    int root = x;
    while (parent[static_cast<size_t>(root)] != root) {
      root = parent[static_cast<size_t>(root)];
    }
    while (parent[static_cast<size_t>(x)] != x) {
      const int next = parent[static_cast<size_t>(x)];
      parent[static_cast<size_t>(x)] = root;
      x = next;
    }
    return root;
  };

  auto unite = [&parent, &find_root](int a, int b) {
    const int root_a = find_root(a);
    const int root_b = find_root(b);
    if (root_a != root_b) {
      parent[static_cast<size_t>(root_a)] = root_b;
    }
  };

  if (eps > 0.0) {
    const double eps2 = eps * eps;
    std::unordered_map<CellKey, std::vector<int>, CellKeyHash> cells;
    cells.reserve(candidates.size());
    for (size_t idx = 0; idx < candidates.size(); ++idx) {
      const auto & xy = candidates[idx].xy;
      const CellKey key{
        static_cast<int64_t>(std::floor(xy.x() / eps)),
        static_cast<int64_t>(std::floor(xy.y() / eps))};
      cells[key].push_back(static_cast<int>(idx));
    }

    for (size_t idx = 0; idx < candidates.size(); ++idx) {
      const auto & xy = candidates[idx].xy;
      const int64_t cx = static_cast<int64_t>(std::floor(xy.x() / eps));
      const int64_t cy = static_cast<int64_t>(std::floor(xy.y() / eps));
      for (int64_t nx = cx - 1; nx <= cx + 1; ++nx) {
        for (int64_t ny = cy - 1; ny <= cy + 1; ++ny) {
          const auto iter = cells.find(CellKey{nx, ny});
          if (iter == cells.end()) {
            continue;
          }
          for (const int other_idx : iter->second) {
            if (other_idx <= static_cast<int>(idx)) {
              continue;
            }
            const Eigen::Vector2d delta =
              candidates[static_cast<size_t>(other_idx)].xy - xy;
            if (delta.squaredNorm() <= eps2) {
              unite(static_cast<int>(idx), other_idx);
            }
          }
        }
      }
    }
  }

  std::vector<std::vector<int>> clusters;
  std::unordered_map<int, size_t> root_to_cluster;
  root_to_cluster.reserve(candidates.size());
  for (size_t idx = 0; idx < candidates.size(); ++idx) {
    const int root = find_root(static_cast<int>(idx));
    const auto inserted = root_to_cluster.emplace(root, clusters.size());
    if (inserted.second) {
      clusters.emplace_back();
    }
    clusters[inserted.first->second].push_back(static_cast<int>(idx));
  }
  return clusters;
}

CornerSet build_corners_from_segments(const std::vector<Segment> & segments, const Params & params)
{
  const std::vector<Candidate> candidates = gather_corner_candidates(segments, params);
  if (candidates.empty()) {
    return CornerSet{};
  }

  const std::vector<std::vector<int>> clusters =
    merge_candidate_indices(candidates, params.corner_merge_eps_m);
  CornerSet corners;
  corners.xy.reserve(clusters.size());
  corners.walls_per_corner.reserve(clusters.size());
  corners.angles_per_corner.reserve(clusters.size());

  for (const auto & cluster : clusters) {
    Eigen::Vector2d merged(0.0, 0.0);
    for (const int candidate_id : cluster) {
      merged += candidates[static_cast<size_t>(candidate_id)].xy;
    }
    merged /= static_cast<double>(cluster.size());
    corners.xy.push_back(merged);

    std::map<int, double> wall_to_angle;
    for (const int candidate_id : cluster) {
      const int wall_id = candidates[static_cast<size_t>(candidate_id)].wall_id;
      if (wall_to_angle.find(wall_id) != wall_to_angle.end()) {
        continue;
      }
      const Segment & wall = segments[static_cast<size_t>(wall_id)];
      const double d1 = (wall.p1 - merged).norm();
      const double d2 = (wall.p2 - merged).norm();
      const Eigen::Vector2d far = d2 > d1 ? wall.p2 : wall.p1;
      wall_to_angle.emplace(wall_id, std::atan2(far.y() - merged.y(), far.x() - merged.x()));
    }

    std::vector<int> walls;
    std::vector<double> angles;
    walls.reserve(wall_to_angle.size());
    angles.reserve(wall_to_angle.size());
    for (const auto & entry : wall_to_angle) {
      walls.push_back(entry.first);
      angles.push_back(entry.second);
    }
    corners.walls_per_corner.push_back(std::move(walls));
    corners.angles_per_corner.push_back(std::move(angles));
  }
  return corners;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr collect_and_filter_points(
  const std::deque<sensor_msgs::msg::PointCloud2> & frames, const Params & params,
  uint32_t * raw_points)
{
  auto filtered = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  size_t raw_count = 0U;
  for (const auto & msg : frames) {
    raw_count += static_cast<size_t>(msg.width) * static_cast<size_t>(msg.height);
  }
  filtered->reserve(raw_count);

  for (const auto & msg : frames) {
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(msg, "z");
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
      const float x = *iter_x;
      const float y = *iter_y;
      const float z = *iter_z;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      if (static_cast<double>(z) < params.z_floor_m ||
        static_cast<double>(z) > params.z_ceiling_m)
      {
        continue;
      }
      const double range_xy = std::hypot(static_cast<double>(x), static_cast<double>(y));
      if (range_xy > params.max_range_m) {
        continue;
      }
      filtered->push_back(pcl::PointXYZ{x, y, z});
    }
  }

  *raw_points = static_cast<uint32_t>(std::min(
    raw_count, static_cast<size_t>(std::numeric_limits<uint32_t>::max())));
  return filtered;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr voxel_downsample(
  const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & input, double voxel_size)
{
  auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  if (voxel_size <= 0.0) {
    *output = *input;
    return output;
  }

  pcl::VoxelGrid<pcl::PointXYZ> voxel;
  voxel.setInputCloud(input);
  const auto leaf = static_cast<float>(voxel_size);
  voxel.setLeafSize(leaf, leaf, leaf);
  voxel.filter(*output);
  return output;
}

class ScanFeaturesNode : public rclcpp::Node
{
public:
  ScanFeaturesNode()
  : rclcpp::Node("bim_scan_features")
  {
    params_ = load_params();
    if (params_.mode != "A") {
      throw std::runtime_error("bim_scan_features supports only window.mode=A");
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, true);

    publisher_ = create_publisher<ScanFeaturesMsg>(
      "/bim/scan_features", rclcpp::QoS(1).reliable().transient_local());
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/livox/lidar", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        handle_cloud(msg);
      });
    service_ = create_service<ControlSrv>(
      "/bim/scan_features/control",
      [this](
        const std::shared_ptr<ControlSrv::Request> request,
        std::shared_ptr<ControlSrv::Response> response) {
        handle_control(request, response);
      });

    RCLCPP_INFO(get_logger(), "bim_scan_features ready; waiting for START control service.");
  }

private:
  Params load_params()
  {
    Params params;
    params.min_frames_for_first_try =
      declare_parameter<int>("window.min_frames_for_first_try", 20);
    params.retry_interval_s = declare_parameter<double>("window.retry_interval_s", 0.5);
    params.max_window_seconds = declare_parameter<double>("window.max_window_seconds", 20.0);
    params.mode = declare_parameter<std::string>("window.mode", "A");

    params.z_floor_m = declare_parameter<double>("filter.z_floor_m", 0.20);
    params.z_ceiling_m = declare_parameter<double>("filter.z_ceiling_m", 2.50);
    params.max_range_m = declare_parameter<double>("filter.max_range_m", 12.0);
    params.voxel_size_m = declare_parameter<double>("filter.voxel_size_m", 0.05);

    params.resolution_2d_m = declare_parameter<double>("raster.resolution_2d_m", 0.05);
    params.min_points_per_cell = declare_parameter<int>("raster.min_points_per_cell", 3);

    params.vote_threshold = declare_parameter<int>("hough.vote_threshold", 20);
    params.min_line_length_m = declare_parameter<double>("hough.min_line_length_m", 0.80);
    params.max_line_gap_m = declare_parameter<double>("hough.max_line_gap_m", 0.30);

    params.merge_angle_deg = declare_parameter<double>("line_merge.merge_angle_deg", 10.0);
    params.merge_dist_m = declare_parameter<double>("line_merge.merge_dist_m", 0.30);
    params.merge_endpoint_gap_m =
      declare_parameter<double>("line_merge.merge_endpoint_gap_m", 0.50);

    params.corner_merge_eps_m = declare_parameter<double>("corner.corner_merge_eps_m", 0.20);
    params.endpoint_extension_m = declare_parameter<double>("corner.endpoint_extension_m", 0.10);
    params.intersection_within_segment =
      declare_parameter<bool>("corner.intersection_within_segment", true);
    params.use_endpoints = declare_parameter<bool>("corner.use_endpoints", false);
    validate_params(params);
    return params;
  }

  static void validate_params(const Params & params)
  {
    if (params.min_frames_for_first_try <= 0) {
      throw std::runtime_error("window.min_frames_for_first_try must be positive");
    }
    if (params.retry_interval_s <= 0.0) {
      throw std::runtime_error("window.retry_interval_s must be positive");
    }
    if (params.max_window_seconds <= 0.0) {
      throw std::runtime_error("window.max_window_seconds must be positive");
    }
    if (params.z_floor_m > params.z_ceiling_m) {
      throw std::runtime_error("filter.z_floor_m must be <= filter.z_ceiling_m");
    }
    if (params.max_range_m <= 0.0) {
      throw std::runtime_error("filter.max_range_m must be positive");
    }
    if (params.resolution_2d_m <= 0.0) {
      throw std::runtime_error("raster.resolution_2d_m must be positive");
    }
    if (params.min_points_per_cell <= 0) {
      throw std::runtime_error("raster.min_points_per_cell must be positive");
    }
    if (params.vote_threshold <= 0) {
      throw std::runtime_error("hough.vote_threshold must be positive");
    }
  }

  void handle_control(
    const std::shared_ptr<ControlSrv::Request> request,
    const std::shared_ptr<ControlSrv::Response> response)
  {
    if (request->action == ControlSrv::Request::ACTION_START) {
      reset_window();
      accumulating_ = true;
      response->success = true;
      response->message = "started";
      RCLCPP_INFO(get_logger(), "scan feature accumulation started");
      return;
    }

    if (request->action == ControlSrv::Request::ACTION_RESET) {
      reset_window();
      response->success = true;
      response->message = "reset";
      RCLCPP_INFO(get_logger(), "scan feature accumulation reset");
      return;
    }

    if (request->action == ControlSrv::Request::ACTION_STOP) {
      accumulating_ = false;
      if (published_window_ || frames_.empty()) {
        response->success = true;
        response->message = published_window_ ? "stopped after publish" : "stopped empty window";
        return;
      }

      ProcessResult result = process_current_window();
      response->success = result.success;
      response->message = result.message;
      if (result.success) {
        publisher_->publish(result.msg);
        published_window_ = true;
      }
      return;
    }

    response->success = false;
    response->message = "unknown action";
  }

  void reset_window()
  {
    frames_.clear();
    accumulating_ = false;
    published_window_ = false;
    have_window_start_ = false;
    have_last_attempt_ = false;
  }

  void handle_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (!accumulating_) {
      return;
    }

    std::optional<sensor_msgs::msg::PointCloud2> base_cloud = transform_cloud_to_base(*msg);
    if (!base_cloud.has_value()) {
      return;
    }

    const rclcpp::Time stamp(msg->header.stamp);
    if (!have_window_start_) {
      window_start_stamp_ = stamp;
      have_window_start_ = true;
    }
    frames_.push_back(std::move(*base_cloud));

    if (static_cast<int>(frames_.size()) < params_.min_frames_for_first_try) {
      return;
    }

    const double elapsed = (stamp - window_start_stamp_).seconds();
    const bool first_attempt = !have_last_attempt_;
    const bool retry_due =
      have_last_attempt_ && (stamp - last_attempt_stamp_).seconds() >= params_.retry_interval_s;
    const bool timeout = elapsed >= params_.max_window_seconds;
    if (!first_attempt && !retry_due && !timeout) {
      return;
    }

    last_attempt_stamp_ = stamp;
    have_last_attempt_ = true;
    ProcessResult result = process_current_window();
    if (result.success) {
      publisher_->publish(result.msg);
      accumulating_ = false;
      published_window_ = true;
      RCLCPP_INFO(
        get_logger(), "published scan features: frames=%u raw=%u wall=%u lines=%u corners=%u",
        result.msg.num_frames, result.msg.num_points, result.msg.num_wall_points,
        result.msg.num_lines, result.msg.num_corners);
      return;
    }

    if (timeout) {
      accumulating_ = false;
      RCLCPP_ERROR(get_logger(), "scan feature extraction timed out: %s", result.message.c_str());
      return;
    }

    RCLCPP_WARN(get_logger(), "scan feature extraction retry: %s", result.message.c_str());
  }

  std::optional<sensor_msgs::msg::PointCloud2> transform_cloud_to_base(
    const sensor_msgs::msg::PointCloud2 & msg)
  {
    const std::string source_frame = msg.header.frame_id.empty() ? "livox_frame" :
      msg.header.frame_id;
    if (source_frame == kFrameId) {
      sensor_msgs::msg::PointCloud2 cloud = msg;
      cloud.header.frame_id = kFrameId;
      return cloud;
    }

    if (!base_from_source_.has_value() || base_from_source_->child_frame_id != source_frame) {
      try {
        base_from_source_ = tf_buffer_->lookupTransform(
          kFrameId, source_frame, tf2::TimePointZero, tf2::durationFromSec(0.2));
        RCLCPP_INFO(
          get_logger(), "cached static transform %s <- %s",
          base_from_source_->header.frame_id.c_str(), base_from_source_->child_frame_id.c_str());
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "waiting for static transform %s <- %s before accumulating scan features: %s",
          kFrameId, source_frame.c_str(), ex.what());
        return std::nullopt;
      }
    }

    sensor_msgs::msg::PointCloud2 transformed;
    tf2::doTransform(msg, transformed, *base_from_source_);
    transformed.header.stamp = msg.header.stamp;
    transformed.header.frame_id = kFrameId;
    return transformed;
  }

  ProcessResult process_current_window() const
  {
    ProcessResult result;
    if (frames_.empty()) {
      result.message = "empty window";
      return result;
    }

    try {
      uint32_t raw_points = 0U;
      pcl::PointCloud<pcl::PointXYZ>::Ptr filtered =
        collect_and_filter_points(frames_, params_, &raw_points);
      pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled =
        voxel_downsample(filtered, params_.voxel_size_m);
      if (downsampled->empty()) {
        result.message = "no wall points after z filter and voxel downsample";
        return result;
      }

      const std::optional<Raster> raster = rasterize_cloud(*downsampled, params_);
      if (!raster.has_value()) {
        result.message = "failed to rasterize wall points";
        return result;
      }

      cv::imwrite("/tmp/scan_features_I_scan.png", raster->i_scan);
      cv::imwrite("/tmp/scan_features_I_clean.png", raster->image);
      const int i_scan_nonzero = cv::countNonZero(raster->i_scan);
      const int i_clean_nonzero = cv::countNonZero(raster->image);

      std::vector<Segment> raw_segments = hough_segments(*raster, params_);
      RCLCPP_INFO(get_logger(), "Hough raw segments: %zu", raw_segments.size());
      save_segments_debug_image(
        *raster, raw_segments, cv::Scalar(0.0, 0.0, 255.0),
        "/tmp/scan_features_raw_hough.png");
      if (raw_segments.empty()) {
        result.message = "no Hough lines";
        return result;
      }

      std::vector<Segment> merged_segments = merge_line_segments(raw_segments, params_);
      save_segments_debug_image(
        *raster, merged_segments, cv::Scalar(255.0, 0.0, 0.0),
        "/tmp/scan_features_merged_lines.png");
      if (merged_segments.empty()) {
        result.message = "no merged lines";
        return result;
      }

      const size_t raw_intersections_count = count_raw_intersections(merged_segments, params_);
      const CornerSet corners = build_corners_from_segments(merged_segments, params_);
      RCLCPP_INFO(
        get_logger(),
        "pipeline: I_scan_px=%d I_clean_px=%d raw_segs=%zu merged_lines=%zu corners_raw=%zu "
        "corners_after_dedup=%zu",
        i_scan_nonzero, i_clean_nonzero, raw_segments.size(), merged_segments.size(),
        raw_intersections_count, corners.xy.size());
      if (corners.xy.empty()) {
        result.message = "no corner candidates";
        return result;
      }

      result.msg = make_message(merged_segments, corners, raw_points, *downsampled);
      result.success = true;
      result.message = "published";
      return result;
    } catch (const std::exception & ex) {
      result.message = ex.what();
      return result;
    }
  }

  ScanFeaturesMsg make_message(
    const std::vector<Segment> & segments, const CornerSet & corners, uint32_t raw_points,
    const pcl::PointCloud<pcl::PointXYZ> & wall_cloud) const
  {
    ScanFeaturesMsg msg;
    msg.header.frame_id = kFrameId;
    msg.header.stamp = frames_.back().header.stamp;

    msg.wall_p1.reserve(segments.size());
    msg.wall_p2.reserve(segments.size());
    msg.wall_angle.reserve(segments.size());
    msg.wall_length.reserve(segments.size());
    for (const auto & segment : segments) {
      msg.wall_p1.push_back(make_point(segment.p1.x(), segment.p1.y()));
      msg.wall_p2.push_back(make_point(segment.p2.x(), segment.p2.y()));
      msg.wall_angle.push_back(static_cast<float>(segment.angle));
      msg.wall_length.push_back(static_cast<float>(segment.length));
    }

    msg.corner_xy.reserve(corners.xy.size());
    msg.corner_type.reserve(corners.xy.size());
    msg.incident_walls_offsets.reserve(corners.xy.size() + 1U);
    msg.incident_walls_offsets.push_back(0);
    for (size_t i = 0; i < corners.xy.size(); ++i) {
      msg.corner_xy.push_back(make_point(corners.xy[i].x(), corners.xy[i].y()));
      msg.corner_type.push_back(2U);
      const auto & walls = corners.walls_per_corner[i];
      const auto & angles = corners.angles_per_corner[i];
      for (size_t j = 0; j < walls.size(); ++j) {
        msg.incident_walls.push_back(walls[j]);
        msg.incident_angles.push_back(static_cast<float>(angles[j]));
      }
      msg.incident_walls_offsets.push_back(static_cast<int32_t>(msg.incident_walls.size()));
    }

    msg.num_frames = static_cast<uint32_t>(std::min(
      frames_.size(), static_cast<size_t>(std::numeric_limits<uint32_t>::max())));
    msg.num_points = raw_points;
    msg.num_wall_points = static_cast<uint32_t>(std::min(
      wall_cloud.size(), static_cast<size_t>(std::numeric_limits<uint32_t>::max())));
    msg.num_lines = static_cast<uint32_t>(segments.size());
    msg.num_corners = static_cast<uint32_t>(corners.xy.size());
    return msg;
  }

  Params params_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::optional<geometry_msgs::msg::TransformStamped> base_from_source_;
  std::deque<sensor_msgs::msg::PointCloud2> frames_;
  bool accumulating_{false};
  bool published_window_{false};
  bool have_window_start_{false};
  bool have_last_attempt_{false};
  rclcpp::Time window_start_stamp_;
  rclcpp::Time last_attempt_stamp_;
  rclcpp::Publisher<ScanFeaturesMsg>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Service<ControlSrv>::SharedPtr service_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanFeaturesNode>());
  rclcpp::shutdown();
  return 0;
}
