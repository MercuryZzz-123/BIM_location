#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

#include "cnpy.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace fs = std::filesystem;
using json = nlohmann::json;

namespace
{
constexpr const char * kFrameId = "map_bim";
constexpr size_t kPointStep = 20;

struct CloudPoint
{
  float x{};
  float y{};
  float z{};
  float rgb{};
  uint8_t stability_id{};
};

struct VoxelKey
{
  int64_t ix{};
  int64_t iy{};
  int64_t iz{};

  bool operator==(const VoxelKey & other) const
  {
    return ix == other.ix && iy == other.iy && iz == other.iz;
  }
};

struct VoxelKeyHash
{
  size_t operator()(const VoxelKey & key) const
  {
    const auto h1 = std::hash<int64_t>{}(key.ix);
    const auto h2 = std::hash<int64_t>{}(key.iy);
    const auto h3 = std::hash<int64_t>{}(key.iz);
    return h1 ^ (h2 << 1U) ^ (h3 << 2U);
  }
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

const cnpy::NpyArray & require_array(
  const cnpy::npz_t & archive, const std::string & name)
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

void set_field(
  sensor_msgs::msg::PointField & field, const std::string & name, uint32_t offset,
  uint8_t datatype)
{
  field.name = name;
  field.offset = offset;
  field.datatype = datatype;
  field.count = 1;
}

uint32_t pack_rgb(uint8_t r, uint8_t g, uint8_t b)
{
  return (static_cast<uint32_t>(r) << 16U) |
         (static_cast<uint32_t>(g) << 8U) |
         static_cast<uint32_t>(b);
}

float rgb_to_float(uint32_t rgb)
{
  float value = 0.0F;
  std::memcpy(&value, &rgb, sizeof(value));
  return value;
}

uint32_t label_color(std::string_view label, uint8_t stability_id)
{
  if (label == "wall") {
    return pack_rgb(220, 65, 55);
  }
  if (label == "column") {
    return pack_rgb(65, 125, 180);
  }
  if (label == "floor") {
    return pack_rgb(150, 150, 150);
  }
  if (label == "ceiling") {
    return pack_rgb(120, 125, 165);
  }
  if (label == "door") {
    return pack_rgb(245, 175, 50);
  }
  if (label == "slab_other") {
    return pack_rgb(110, 170, 115);
  }
  if (stability_id == 1U) {
    return pack_rgb(235, 235, 235);
  }
  if (stability_id == 2U) {
    return pack_rgb(180, 180, 180);
  }
  return pack_rgb(120, 120, 120);
}

std::string unicode_label_at(const cnpy::NpyArray & labels, size_t index)
{
  const char * base = labels.data<char>() + index * labels.word_size;
  std::string out;

  if (labels.word_size % sizeof(uint32_t) == 0U) {
    const size_t chars = labels.word_size / sizeof(uint32_t);
    for (size_t i = 0; i < chars; ++i) {
      uint32_t codepoint = 0U;
      std::memcpy(&codepoint, base + i * sizeof(uint32_t), sizeof(uint32_t));
      if (codepoint == 0U) {
        break;
      }
      out.push_back(codepoint < 128U ? static_cast<char>(codepoint) : '?');
    }
    return out;
  }

  for (size_t i = 0; i < labels.word_size; ++i) {
    if (base[i] == '\0') {
      break;
    }
    out.push_back(base[i]);
  }
  return out;
}

VoxelKey voxel_key(float x, float y, float z, double voxel)
{
  return VoxelKey{
    static_cast<int64_t>(std::floor(static_cast<double>(x) / voxel)),
    static_cast<int64_t>(std::floor(static_cast<double>(y) / voxel)),
    static_cast<int64_t>(std::floor(static_cast<double>(z) / voxel))};
}

sensor_msgs::msg::PointCloud2 make_cloud_msg(
  const fs::path & path, double voxel, const rclcpp::Time & stamp,
  rclcpp::Logger logger)
{
  const auto archive = cnpy::npz_load(path_string(path));
  const auto & xyz = require_array(archive, "xyz");
  const auto & labels = require_array(archive, "label");
  const auto & stability = require_array(archive, "stability_id");
  const auto & normals = require_array(archive, "normals");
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
  const auto * stability_data = stability.data<uint8_t>();
  std::vector<CloudPoint> points;
  points.reserve(n);

  std::unordered_set<VoxelKey, VoxelKeyHash> seen;
  if (voxel > 0.0) {
    seen.reserve(n);
  }

  for (size_t i = 0; i < n; ++i) {
    const float x = xyz_data[i * 3U + 0U];
    const float y = xyz_data[i * 3U + 1U];
    const float z = xyz_data[i * 3U + 2U];
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;
    }
    if (voxel > 0.0) {
      const auto key = voxel_key(x, y, z, voxel);
      if (!seen.insert(key).second) {
        continue;
      }
    }
    const uint8_t stability_id = stability_data[i];
    const auto color = label_color(unicode_label_at(labels, i), stability_id);
    points.push_back(CloudPoint{x, y, z, rgb_to_float(color), stability_id});
  }

  sensor_msgs::msg::PointCloud2 msg;
  msg.header.frame_id = kFrameId;
  msg.header.stamp = stamp;
  msg.height = 1;
  msg.width = static_cast<uint32_t>(points.size());
  msg.is_bigendian = false;
  msg.is_dense = false;
  msg.fields.resize(5);
  set_field(msg.fields[0], "x", 0, sensor_msgs::msg::PointField::FLOAT32);
  set_field(msg.fields[1], "y", 4, sensor_msgs::msg::PointField::FLOAT32);
  set_field(msg.fields[2], "z", 8, sensor_msgs::msg::PointField::FLOAT32);
  set_field(msg.fields[3], "rgb", 12, sensor_msgs::msg::PointField::FLOAT32);
  set_field(msg.fields[4], "stability_id", 16, sensor_msgs::msg::PointField::UINT8);
  msg.point_step = kPointStep;
  msg.row_step = msg.point_step * msg.width;
  msg.data.assign(msg.row_step, 0U);

  for (size_t i = 0; i < points.size(); ++i) {
    auto * ptr = msg.data.data() + i * kPointStep;
    std::memcpy(ptr + 0, &points[i].x, sizeof(float));
    std::memcpy(ptr + 4, &points[i].y, sizeof(float));
    std::memcpy(ptr + 8, &points[i].z, sizeof(float));
    std::memcpy(ptr + 12, &points[i].rgb, sizeof(float));
    std::memcpy(ptr + 16, &points[i].stability_id, sizeof(uint8_t));
  }

  RCLCPP_INFO(
    logger, "loaded M_sem: raw_points=%zu downsampled_points=%zu voxel=%.3f",
    n, points.size(), voxel);
  return msg;
}

nav_msgs::msg::OccupancyGrid make_occ_msg(
  const fs::path & npy_path, const fs::path & meta_path, const rclcpp::Time & stamp,
  rclcpp::Logger logger)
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
  const size_t height = grid.shape[0];
  const size_t width = grid.shape[1];
  if (shape[0] != height || shape[1] != width) {
    throw std::runtime_error("G_occ_meta shape does not match G_occ.npy");
  }

  nav_msgs::msg::OccupancyGrid msg;
  msg.header.frame_id = kFrameId;
  msg.header.stamp = stamp;
  msg.info.map_load_time = stamp;
  msg.info.resolution = meta.at("resolution").get<float>();
  msg.info.width = static_cast<uint32_t>(width);
  msg.info.height = static_cast<uint32_t>(height);
  msg.info.origin.position.x = origin[0];
  msg.info.origin.position.y = origin[1];
  msg.info.origin.position.z = 0.0;
  msg.info.origin.orientation.w = 1.0;
  msg.data.resize(width * height);

  const auto * data = grid.data<uint8_t>();
  size_t free_count = 0U;
  size_t occupied_count = 0U;
  size_t unknown_count = 0U;
  for (size_t i = 0; i < width * height; ++i) {
    if (data[i] == 0U) {
      msg.data[i] = 0;
      ++free_count;
    } else if (data[i] == 1U) {
      msg.data[i] = 100;
      ++occupied_count;
    } else {
      msg.data[i] = -1;
      ++unknown_count;
    }
  }

  RCLCPP_INFO(
    logger, "loaded G_occ: width=%zu height=%zu free=%zu occupied=%zu unknown=%zu",
    width, height, free_count, occupied_count, unknown_count);
  return msg;
}

nav_msgs::msg::OccupancyGrid make_dist_msg(
  const fs::path & path, const rclcpp::Time & stamp, rclcpp::Logger logger)
{
  const auto archive = cnpy::npz_load(path_string(path));
  const auto & dist = require_array(archive, "dist_m");
  const auto & origin_arr = require_array(archive, "origin");
  const auto & resolution_arr = require_array(archive, "resolution");
  const auto & shape_arr = require_array(archive, "shape");

  require_rank(dist, "G_dist.dist_m", 2);
  require_word_size(dist, "G_dist.dist_m", sizeof(float));
  require_shape_1d(origin_arr, "G_dist.origin", 2, sizeof(float));
  require_rank(resolution_arr, "G_dist.resolution", 0);
  require_word_size(resolution_arr, "G_dist.resolution", sizeof(float));
  require_shape_1d(shape_arr, "G_dist.shape", 2, sizeof(int32_t));

  const size_t height = dist.shape[0];
  const size_t width = dist.shape[1];
  const auto * shape_data = shape_arr.data<int32_t>();
  if (shape_data[0] != static_cast<int32_t>(height) ||
    shape_data[1] != static_cast<int32_t>(width))
  {
    throw std::runtime_error("G_dist.shape does not match dist_m");
  }

  const auto * dist_data = dist.data<float>();
  float max_dist = 0.0F;
  for (size_t i = 0; i < width * height; ++i) {
    if (std::isfinite(dist_data[i])) {
      max_dist = std::max(max_dist, dist_data[i]);
    }
  }

  nav_msgs::msg::OccupancyGrid msg;
  msg.header.frame_id = kFrameId;
  msg.header.stamp = stamp;
  msg.info.map_load_time = stamp;
  msg.info.resolution = resolution_arr.data<float>()[0];
  msg.info.width = static_cast<uint32_t>(width);
  msg.info.height = static_cast<uint32_t>(height);
  msg.info.origin.position.x = origin_arr.data<float>()[0];
  msg.info.origin.position.y = origin_arr.data<float>()[1];
  msg.info.origin.position.z = 0.0;
  msg.info.origin.orientation.w = 1.0;
  msg.data.resize(width * height);

  for (size_t i = 0; i < width * height; ++i) {
    const float value = std::isfinite(dist_data[i]) ? dist_data[i] : 0.0F;
    const float scaled = max_dist > 0.0F ? value / max_dist * 100.0F : 0.0F;
    msg.data[i] = static_cast<int8_t>(
      std::lround(std::clamp(scaled, 0.0F, 100.0F)));
  }

  RCLCPP_INFO(
    logger, "loaded G_dist: width=%zu height=%zu max_dist=%.3f", width, height,
    max_dist);
  return msg;
}

visualization_msgs::msg::MarkerArray make_line_markers(
  const fs::path & path, const rclcpp::Time & stamp, rclcpp::Logger logger)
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

  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = kFrameId;
  marker.header.stamp = stamp;
  marker.ns = "bim_l_map";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 0.05;
  marker.color.r = 0.05F;
  marker.color.g = 0.45F;
  marker.color.b = 1.0F;
  marker.color.a = 1.0F;
  marker.points.reserve(n * 2U);

  const auto * p1_data = p1.data<float>();
  const auto * p2_data = p2.data<float>();
  for (size_t i = 0; i < n; ++i) {
    geometry_msgs::msg::Point a;
    geometry_msgs::msg::Point b;
    a.x = p1_data[i * 2U + 0U];
    a.y = p1_data[i * 2U + 1U];
    a.z = 0.0;
    b.x = p2_data[i * 2U + 0U];
    b.y = p2_data[i * 2U + 1U];
    b.z = 0.0;
    marker.points.push_back(a);
    marker.points.push_back(b);
  }

  visualization_msgs::msg::MarkerArray msg;
  msg.markers.push_back(marker);
  RCLCPP_INFO(logger, "loaded L_map: lines=%zu", n);
  return msg;
}

visualization_msgs::msg::MarkerArray make_corner_markers(
  const fs::path & path, const rclcpp::Time & stamp, rclcpp::Logger logger)
{
  const auto archive = cnpy::npz_load(path_string(path));
  const auto & xy = require_array(archive, "xy");
  const auto & corner_type = require_array(archive, "corner_type");
  const auto & offsets = require_array(archive, "incident_walls_offsets");
  const auto & walls = require_array(archive, "incident_walls");
  const auto & angles = require_array(archive, "incident_angles");

  require_shape_2d(xy, "C_map.xy", 2, sizeof(float));
  const size_t n = xy.shape[0];
  require_shape_1d(corner_type, "C_map.corner_type", n, sizeof(uint8_t));
  require_shape_1d(offsets, "C_map.incident_walls_offsets", n + 1U, sizeof(int32_t));
  require_rank(walls, "C_map.incident_walls", 1);
  require_word_size(walls, "C_map.incident_walls", sizeof(int32_t));
  require_rank(angles, "C_map.incident_angles", 1);
  require_word_size(angles, "C_map.incident_angles", sizeof(float));
  if (walls.shape[0] != angles.shape[0]) {
    throw std::runtime_error("C_map incident wall/angle length mismatch");
  }

  const auto * xy_data = xy.data<float>();
  const auto * type_data = corner_type.data<uint8_t>();
  visualization_msgs::msg::MarkerArray msg;
  msg.markers.reserve(n);

  for (size_t i = 0; i < n; ++i) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = kFrameId;
    marker.header.stamp = stamp;
    marker.ns = "bim_c_map";
    marker.id = static_cast<int32_t>(i);
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = xy_data[i * 2U + 0U];
    marker.pose.position.y = xy_data[i * 2U + 1U];
    marker.pose.position.z = 0.0;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.16;
    marker.scale.y = 0.16;
    marker.scale.z = 0.16;
    marker.color.r = type_data[i] >= 2U ? 1.0F : 0.45F;
    marker.color.g = type_data[i] >= 2U ? 0.55F : 1.0F;
    marker.color.b = 0.05F;
    marker.color.a = 1.0F;
    msg.markers.push_back(marker);
  }

  RCLCPP_INFO(
    logger, "loaded C_map: corners=%zu incident_refs=%zu", n, walls.shape[0]);
  return msg;
}

void read_r_map(const fs::path & path, rclcpp::Logger logger)
{
  const auto value = load_json(path);
  if (!value.contains("rooms") || !value.at("rooms").is_array() ||
    !value.contains("doors") || !value.at("doors").is_array())
  {
    throw std::runtime_error("R_map.json must contain rooms[] and doors[]");
  }
  RCLCPP_INFO(
    logger, "loaded R_map: rooms=%zu doors=%zu", value.at("rooms").size(),
    value.at("doors").size());
}

void read_d_map(const fs::path & npz_path, const fs::path & index_path, rclcpp::Logger logger)
{
  const auto archive = cnpy::npz_load(path_string(npz_path));
  const auto & triplet = require_array(archive, "triplet");
  const auto & side_lengths = require_array(archive, "side_lengths");
  const auto & wall_angles = require_array(archive, "wall_angles");
  const auto & hashes = require_array(archive, "hash");
  require_shape_2d(triplet, "D_map.triplet", 3, sizeof(int32_t));
  const size_t n = triplet.shape[0];
  require_shape_2d(side_lengths, "D_map.side_lengths", 3, sizeof(float));
  require_shape_2d(wall_angles, "D_map.wall_angles", 3, sizeof(float));
  if (side_lengths.shape[0] != n || wall_angles.shape[0] != n) {
    throw std::runtime_error("D_map descriptor row mismatch");
  }
  require_shape_1d(hashes, "D_map.hash", n, sizeof(uint64_t));

  const auto index = load_json(index_path);
  if (!index.contains("hash_to_triplets") || !index.at("hash_to_triplets").is_object()) {
    throw std::runtime_error("D_map_index.json missing hash_to_triplets object");
  }
  RCLCPP_INFO(
    logger, "loaded D_map: triplets=%zu hash_bins=%zu", n,
    index.at("hash_to_triplets").size());
}

}  // namespace

class BimMapServer : public rclcpp::Node
{
public:
  BimMapServer()
  : Node("bim_map_server")
  {
    data_dir_ = declare_parameter<std::string>(
      "bim_data_dir", "/home/zyj/bim_ws/bim_offline/output");
    publish_m_sem_ = declare_parameter<bool>("publish_M_sem", true);
    publish_g_occ_ = declare_parameter<bool>("publish_G_occ", true);
    publish_g_dist_ = declare_parameter<bool>("publish_G_dist", true);
    publish_l_map_ = declare_parameter<bool>("publish_L_map", true);
    publish_c_map_ = declare_parameter<bool>("publish_C_map", true);
    m_sem_downsample_voxel_ = declare_parameter<double>("M_sem_downsample_voxel", 0.10);
    heartbeat_rate_hz_ = declare_parameter<double>("heartbeat_rate_hz", 1.0);

    if (!fs::is_directory(data_dir_)) {
      throw std::runtime_error("bim_data_dir is not a directory: " + data_dir_);
    }
    if (heartbeat_rate_hz_ <= 0.0) {
      throw std::runtime_error("heartbeat_rate_hz must be > 0");
    }

    RCLCPP_INFO(
      get_logger(),
      "parameters: bim_data_dir=%s publish_M_sem=%s M_sem_downsample_voxel=%.3f "
      "publish_G_occ=%s publish_G_dist=%s publish_L_map=%s publish_C_map=%s "
      "heartbeat_rate_hz=%.3f",
      data_dir_.c_str(), publish_m_sem_ ? "true" : "false", m_sem_downsample_voxel_,
      publish_g_occ_ ? "true" : "false", publish_g_dist_ ? "true" : "false",
      publish_l_map_ ? "true" : "false", publish_c_map_ ? "true" : "false",
      heartbeat_rate_hz_);

    const auto qos = rclcpp::QoS(1).transient_local();
    if (publish_m_sem_) {
      m_sem_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/bim/M_sem", qos);
    }
    if (publish_g_occ_) {
      g_occ_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/bim/G_occ", qos);
    }
    if (publish_g_dist_) {
      g_dist_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/bim/G_dist", qos);
    }
    if (publish_l_map_) {
      l_map_pub_ =
        create_publisher<visualization_msgs::msg::MarkerArray>("/bim/L_map", qos);
    }
    if (publish_c_map_) {
      c_map_pub_ =
        create_publisher<visualization_msgs::msg::MarkerArray>("/bim/C_map", qos);
    }

    load_and_publish();

    const auto period =
      std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / heartbeat_rate_hz_));
    heartbeat_timer_ = create_wall_timer(period, [this]() {
        RCLCPP_INFO(get_logger(), "alive");
      });
  }

private:
  void load_and_publish()
  {
    const fs::path dir(data_dir_);
    RCLCPP_INFO(get_logger(), "loading BIM artifacts from %s", data_dir_.c_str());
    const auto stamp = now();

    auto m_sem_msg = make_cloud_msg(
      dir / "M_sem.npz", m_sem_downsample_voxel_, stamp, get_logger());
    auto g_occ_msg = make_occ_msg(
      dir / "G_occ.npy", dir / "G_occ_meta.json", stamp, get_logger());
    auto g_dist_msg = make_dist_msg(dir / "G_dist.npz", stamp, get_logger());
    auto l_map_msg = make_line_markers(dir / "L_map.npz", stamp, get_logger());
    auto c_map_msg = make_corner_markers(dir / "C_map.npz", stamp, get_logger());
    read_r_map(dir / "R_map.json", get_logger());
    read_d_map(dir / "D_map.npz", dir / "D_map_index.json", get_logger());

    if (m_sem_pub_) {
      m_sem_pub_->publish(m_sem_msg);
    }
    if (g_occ_pub_) {
      g_occ_pub_->publish(g_occ_msg);
    }
    if (g_dist_pub_) {
      g_dist_pub_->publish(g_dist_msg);
    }
    if (l_map_pub_) {
      l_map_pub_->publish(l_map_msg);
    }
    if (c_map_pub_) {
      c_map_pub_->publish(c_map_msg);
    }
    RCLCPP_INFO(get_logger(), "published BIM map topics");
  }

  std::string data_dir_;
  bool publish_m_sem_{true};
  bool publish_g_occ_{true};
  bool publish_g_dist_{true};
  bool publish_l_map_{true};
  bool publish_c_map_{true};
  double m_sem_downsample_voxel_{0.10};
  double heartbeat_rate_hz_{1.0};

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_sem_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr g_occ_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr g_dist_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr l_map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr c_map_pub_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<BimMapServer>());
  } catch (const std::exception & err) {
    RCLCPP_FATAL(rclcpp::get_logger("bim_map_server"), "%s", err.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
