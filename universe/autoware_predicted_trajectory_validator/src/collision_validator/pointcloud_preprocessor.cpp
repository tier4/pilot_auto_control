// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware/predicted_trajectory_validator/collision_validator/pointcloud_preprocessor.hpp"

#include <autoware_utils_geometry/geometry.hpp>
#include <rclcpp/logging.hpp>

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <boost/geometry.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

#include <algorithm>
#include <array>
#include <bitset>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::predicted_trajectory_validator::collision_validator
{
namespace
{
using autoware_utils_geometry::Point3d;
using sensor_msgs::msg::PointField;

constexpr const char * kClassIdField = "class_id";

struct ClassifiedPoint
{
  Point3d point;
  uint8_t class_id;
};

struct Voxel
{
  Point3d centroid;
  size_t raw_point_count;
  PointCloudClassification classification;
};

struct Roi
{
  double x_min;
  double x_max;
  double lateral;
  double z_low;
  double z_high;
  Polygon2d footprint;
};

bool has_point_field(
  const sensor_msgs::msg::PointCloud2 & pointcloud, const std::string & field_name,
  const uint8_t datatype, const uint32_t size)
{
  const auto it = std::find_if(
    pointcloud.fields.begin(), pointcloud.fields.end(),
    [&](const auto & field) { return field.name == field_name; });
  return it != pointcloud.fields.end() && it->datatype == datatype && it->count == 1U &&
         it->offset <= pointcloud.point_step && size <= pointcloud.point_step - it->offset;
}

// Same layout conditions as the vegetation pointcloud of autoware_mppi_optimizer.
bool has_supported_layout(const sensor_msgs::msg::PointCloud2 & pointcloud)
{
  const bool contiguous =
    pointcloud.point_step > 0U &&
    static_cast<size_t>(pointcloud.row_step) ==
      static_cast<size_t>(pointcloud.width) * pointcloud.point_step &&
    pointcloud.data.size() == static_cast<size_t>(pointcloud.row_step) * pointcloud.height;
  return contiguous && !pointcloud.is_bigendian &&
         has_point_field(pointcloud, "x", PointField::FLOAT32, 4U) &&
         has_point_field(pointcloud, "y", PointField::FLOAT32, 4U) &&
         has_point_field(pointcloud, "z", PointField::FLOAT32, 4U) &&
         has_point_field(pointcloud, kClassIdField, PointField::UINT8, 1U);
}

// Ego-footprint exclusion, ROI crop and class selection.
std::vector<ClassifiedPoint> extract_points_in_roi(
  const sensor_msgs::msg::PointCloud2 & pointcloud, const Roi & roi,
  const std::bitset<kNumPointCloudClassIds> & target_class_mask)
{
  std::vector<ClassifiedPoint> cropped_pointcloud;
  cropped_pointcloud.reserve(pointcloud.width * pointcloud.height);
  sensor_msgs::PointCloud2ConstIterator<float> it_x(pointcloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> it_y(pointcloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> it_z(pointcloud, "z");
  sensor_msgs::PointCloud2ConstIterator<uint8_t> it_class_id(pointcloud, kClassIdField);
  for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++it_class_id) {
    const uint8_t class_id = *it_class_id;
    if (!target_class_mask[class_id]) continue;
    const float x = *it_x;
    const float y = *it_y;
    const float z = *it_z;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
    if (x < roi.x_min || x > roi.x_max) continue;
    if (std::abs(y) > roi.lateral) continue;
    if (z < roi.z_low || z >= roi.z_high) continue;
    if (boost::geometry::within(Point2d{x, y}, roi.footprint)) continue;
    cropped_pointcloud.push_back(ClassifiedPoint{Point3d{x, y, z}, class_id});
  }
  return cropped_pointcloud;
}

// Points of different classes in the same cell are kept in different voxels.
std::vector<Voxel> voxelize(
  const std::vector<ClassifiedPoint> & cropped_pointcloud, const double voxel_size)
{
  constexpr int kAxisBits = 18;
  constexpr int64_t kGridOffset = int64_t{1} << (kAxisBits - 1);
  constexpr uint64_t kAxisMask = (uint64_t{1} << kAxisBits) - 1;
  struct Accumulator
  {
    double sum_x{0.0};
    double sum_y{0.0};
    double sum_z{0.0};
    size_t count{0};
    uint8_t class_id{0};
  };

  const double inverse_voxel_size = 1.0 / voxel_size;
  const auto grid_key = [&](const double coordinate) {
    return static_cast<uint64_t>(
             static_cast<int64_t>(std::floor(coordinate * inverse_voxel_size)) + kGridOffset) &
           kAxisMask;
  };

  std::unordered_map<uint64_t, size_t> index_of_key;
  index_of_key.reserve(cropped_pointcloud.size());
  std::vector<Accumulator> accumulators;
  for (const auto & classified_point : cropped_pointcloud) {
    const auto & p = classified_point.point;
    const uint64_t key = grid_key(p.x()) | (grid_key(p.y()) << kAxisBits) |
                         (grid_key(p.z()) << (2 * kAxisBits)) |
                         (static_cast<uint64_t>(classified_point.class_id) << (3 * kAxisBits));
    const auto [it, inserted] = index_of_key.try_emplace(key, accumulators.size());
    if (inserted) {
      accumulators.emplace_back();
      accumulators.back().class_id = classified_point.class_id;
    }
    auto & accumulator = accumulators[it->second];
    accumulator.sum_x += p.x();
    accumulator.sum_y += p.y();
    accumulator.sum_z += p.z();
    ++accumulator.count;
  }

  std::vector<Voxel> voxels;
  voxels.reserve(accumulators.size());
  for (const auto & accumulator : accumulators) {
    const auto n = static_cast<double>(accumulator.count);
    voxels.push_back(
      Voxel{
        Point3d{accumulator.sum_x / n, accumulator.sum_y / n, accumulator.sum_z / n},
        accumulator.count, static_cast<PointCloudClassification>(accumulator.class_id)});
  }
  return voxels;
}

// Uniform subsampling of the voxels to bound the clustering time.
std::vector<Voxel> subsample(std::vector<Voxel> voxels, const size_t max_voxels)
{
  if (voxels.size() <= max_voxels) {
    return voxels;
  }
  const size_t stride = (voxels.size() + max_voxels - 1) / max_voxels;
  std::vector<Voxel> subsampled;
  subsampled.reserve(voxels.size() / stride + 1);
  for (size_t i = 0; i < voxels.size(); i += stride) {
    subsampled.push_back(voxels[i]);
  }
  return subsampled;
}

std::vector<pcl::PointIndices> cluster_voxels(
  const std::vector<Voxel> & voxels, const double cluster_tolerance)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr voxel_pointcloud(new pcl::PointCloud<pcl::PointXYZ>);
  voxel_pointcloud->reserve(voxels.size());
  for (const auto & voxel : voxels) {
    voxel_pointcloud->push_back(
      pcl::PointXYZ(
        static_cast<float>(voxel.centroid.x()), static_cast<float>(voxel.centroid.y()),
        static_cast<float>(voxel.centroid.z())));
  }

  std::vector<pcl::PointIndices> cluster_indices;
  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
  tree->setInputCloud(voxel_pointcloud);
  pcl::EuclideanClusterExtraction<pcl::PointXYZ> extraction;
  extraction.setClusterTolerance(cluster_tolerance);
  // No size filter here: clusters are filtered later by the raw (before voxel grid) point count.
  extraction.setMinClusterSize(1);
  extraction.setMaxClusterSize(static_cast<int>(voxel_pointcloud->size()));
  extraction.setSearchMethod(tree);
  extraction.setInputCloud(voxel_pointcloud);
  extraction.extract(cluster_indices);
  return cluster_indices;
}

// Points of each cluster (base_link) -> map through the ego pose at the pointcloud stamp.
// Points that belong to no cluster are dropped.
std::vector<PointCluster> to_map_clusters(
  const std::vector<Voxel> & voxels, const std::vector<pcl::PointIndices> & cluster_indices,
  const geometry_msgs::msg::Pose & ego_pose, const size_t min_cluster_size)
{
  const double yaw = autoware_utils_geometry::get_rpy(ego_pose).z;
  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);
  std::vector<PointCluster> clusters;
  clusters.reserve(cluster_indices.size());
  for (const auto & indices : cluster_indices) {
    size_t raw_point_count = 0;
    for (const auto index : indices.indices) {
      raw_point_count += voxels[static_cast<size_t>(index)].raw_point_count;
    }
    if (raw_point_count < min_cluster_size) {
      continue;
    }
    PointCluster cluster;
    cluster.classification = voxels[static_cast<size_t>(indices.indices.front())].classification;
    cluster.raw_point_count = raw_point_count;
    cluster.points.reserve(indices.indices.size());
    double sum_x = 0.0;
    double sum_y = 0.0;
    for (const auto index : indices.indices) {
      const auto & p = voxels[static_cast<size_t>(index)].centroid;
      const double map_x = ego_pose.position.x + cos_yaw * p.x() - sin_yaw * p.y();
      const double map_y = ego_pose.position.y + sin_yaw * p.x() + cos_yaw * p.y();
      cluster.points.emplace_back(map_x, map_y);
      sum_x += map_x;
      sum_y += map_y;
    }
    const auto n = static_cast<double>(cluster.points.size());
    cluster.centroid = Point2d{sum_x / n, sum_y / n};
    clusters.push_back(std::move(cluster));
  }
  return clusters;
}

std::map<PointCloudClassification, std::vector<Voxel>> split_by_class(
  const std::vector<Voxel> & voxels)
{
  std::map<PointCloudClassification, std::vector<Voxel>> voxels_by_class;
  for (const auto & voxel : voxels) {
    voxels_by_class[voxel.classification].push_back(voxel);
  }
  return voxels_by_class;
}
}  // namespace

// TODO(h.sugahara): use autoware::point_types::to_pointcloud_classification once the cores without
// it (v4.4) are no longer supported.
std::optional<PointCloudClassification> pointcloud_class_from_name(const std::string & name)
{
  using C = PointCloudClassification;
  static const std::array<std::pair<std::string_view, C>, 13> kNames{{
    {"car", C::CAR},
    {"truck", C::TRUCK},
    {"bus", C::BUS},
    {"motorcycle", C::MOTORCYCLE},
    {"bicycle", C::BICYCLE},
    {"pedestrian", C::PEDESTRIAN},
    {"animal", C::ANIMAL},
    {"hazard", C::HAZARD},
    {"flat_surface", C::FLAT_SURFACE},
    {"structure", C::STRUCTURE},
    {"vegetation", C::VEGETATION},
    {"noise", C::NOISE},
    {"invalid", C::INVALID},
  }};
  const auto it = std::find_if(
    kNames.begin(), kNames.end(), [&](const auto & entry) { return entry.first == name; });
  if (it == kNames.end()) {
    return std::nullopt;
  }
  return it->second;
}

PointCloudPreprocessor::PointCloudPreprocessor(
  const rclcpp::Logger & logger, const PointCloudParam & param,
  std::shared_ptr<autoware_utils_debug::TimeKeeper> time_keeper)
: logger_(logger), time_keeper_(std::move(time_keeper)), param_(param)
{
}

void PointCloudPreprocessor::update_parameters(const PointCloudParam & param)
{
  param_ = param;
}

double PointCloudPreprocessor::z_min(const vehicle_info_utils::VehicleInfo & vehicle_info) const
{
  return vehicle_info.min_height_offset_m + param_.z_margin_low;
}

double PointCloudPreprocessor::z_max(const vehicle_info_utils::VehicleInfo & vehicle_info) const
{
  return vehicle_info.max_height_offset_m + param_.z_margin_high;
}

std::optional<PointCloudClusters> PointCloudPreprocessor::process(
  const sensor_msgs::msg::PointCloud2 & pointcloud, const nav_msgs::msg::Odometry & odom,
  const vehicle_info_utils::VehicleInfo & vehicle_info)
{
  try {
    return process_frame(pointcloud, odom, vehicle_info);
  } catch (const std::exception & e) {
    RCLCPP_WARN_THROTTLE(
      logger_, steady_clock_, 5000, "pointcloud preprocessing skipped: %s", e.what());
    return std::nullopt;
  }
}

std::optional<PointCloudClusters> PointCloudPreprocessor::process_frame(
  const sensor_msgs::msg::PointCloud2 & pointcloud, const nav_msgs::msg::Odometry & odom,
  const vehicle_info_utils::VehicleInfo & vehicle_info)
{
  const rclcpp::Time stamp(pointcloud.header.stamp);
  if (pointcloud.header.frame_id != kExpectedFrame) {
    RCLCPP_WARN_THROTTLE(
      logger_, steady_clock_, 5000, "pointcloud frame_id is '%s', expected '%s'. Frame dropped.",
      pointcloud.header.frame_id.c_str(), kExpectedFrame);
    return std::nullopt;
  }
  if (pointcloud.width * pointcloud.height == 0) {
    return PointCloudClusters{{}, stamp};
  }
  const bool has_class_id = std::any_of(
    pointcloud.fields.begin(), pointcloud.fields.end(),
    [](const auto & field) { return field.name == kClassIdField; });
  if (!has_class_id) {
    // TODO(h.sugahara): treat this as a failure once the planning simulator publishes class_id.
    RCLCPP_ERROR_ONCE(logger_, "pointcloud has no class_id field. No cluster is evaluated.");
    return PointCloudClusters{{}, stamp};
  }
  if (!has_supported_layout(pointcloud)) {
    RCLCPP_WARN_THROTTLE(
      logger_, steady_clock_, 5000, "pointcloud has an unsupported layout. Frame dropped.");
    return std::nullopt;
  }

  // The height bounds come from vehicle_info (base_link is on the ground plane).
  const double v_ego = odom.twist.twist.linear.x;
  Roi roi;
  roi.x_min = vehicle_info.min_longitudinal_offset_m - std::max(-v_ego, 0.0) * param_.horizon -
              param_.roi_rear;
  roi.x_max = vehicle_info.max_longitudinal_offset_m + std::max(v_ego, 0.0) * param_.horizon +
              param_.roi_front_margin;
  roi.lateral = param_.roi_lateral;
  roi.z_low = z_min(vehicle_info);
  roi.z_high = z_max(vehicle_info);
  roi.footprint.outer() = vehicle_info.createFootprint(0.0);
  boost::geometry::correct(roi.footprint);

  time_keeper_->start_track("crop_and_voxelize");
  const auto voxels = subsample(
    voxelize(extract_points_in_roi(pointcloud, roi, param_.target_class_mask), param_.voxel_size),
    param_.max_voxels);
  time_keeper_->end_track("crop_and_voxelize");

  time_keeper_->start_track("clustering");
  std::vector<PointCluster> clusters;
  for (const auto & [classification, class_voxels] : split_by_class(voxels)) {
    auto class_clusters = to_map_clusters(
      class_voxels, cluster_voxels(class_voxels, param_.cluster_tolerance), odom.pose.pose,
      param_.min_cluster_size);
    std::move(class_clusters.begin(), class_clusters.end(), std::back_inserter(clusters));
  }
  time_keeper_->end_track("clustering");

  return PointCloudClusters{std::move(clusters), stamp};
}
}  // namespace autoware::predicted_trajectory_validator::collision_validator
