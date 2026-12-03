// Angle brackets on purpose: src/ still contains a stale, read-only duplicate
// of map_manager.h (owned by another user). A quoted include would resolve to
// that sibling file before include/. Remove the duplicate to switch back.
#include <raliloc2/map_manager.h>

#include <chrono>
#include <cmath>
#include <sensor_msgs/PointCloud2.h>
#include <ros/topic.h>

namespace raliloc2 {

MapManager::~MapManager() { shutdown(); }

void MapManager::configure(ros::NodeHandle& nh, const std::string& topic,
                           double interval, double timeout, bool reload_once) {
  nh_ = nh;
  topic_ = topic;
  reload_interval_ = std::max(interval, 0.1);
  reload_timeout_ = std::max(timeout, 0.1);
  reload_once_ = reload_once;
}

bool MapManager::fetchMapPoints(double timeout, std::vector<Vec3>* points) {
  const auto msg = ros::topic::waitForMessage<sensor_msgs::PointCloud2>(
      topic_, nh_, ros::Duration(timeout));
  if (!msg) {
    return false;
  }
  *points = pointCloudMsgToVec(*msg);
  return true;
}

void MapManager::replaceMap(std::vector<Vec3> points) {
  // Build the spatial index outside the mutex. The old map remains queryable
  // while a replacement map is being converted and indexed.
  PointCloudPtr cloud = toPclCloud(points);
  std::unique_ptr<pcl::KdTreeFLANN<PointT>> tree(
      new pcl::KdTreeFLANN<PointT>());
  if (cloud && !cloud->empty()) {
    tree->setSortedResults(false);
    tree->setInputCloud(cloud);
  }

  std::lock_guard<std::mutex> lock(mutex_);
  map_cloud_ = cloud;
  map_tree_ = std::move(tree);
  loaded_ = true;
}

bool MapManager::loadMap(double timeout) {
  std::vector<Vec3> points;
  if (!fetchMapPoints(timeout, &points)) {
    ROS_WARN("Global map load timeout, ICP will be skipped until map is available");
    std::lock_guard<std::mutex> lock(mutex_);
    map_cloud_.reset();
    map_tree_.reset();
    loaded_ = false;
    return false;
  }

  replaceMap(std::move(points));
  return true;
}

void MapManager::startReloadIfEnabled(bool enabled) {
  if (!enabled || reload_thread_.joinable() ||
      (reload_once_ && isLoaded())) {
    return;
  }
  stop_.store(false);
  reload_thread_ = std::thread(&MapManager::reloadLoop, this);
}

void MapManager::shutdown() {
  stop_.store(true);
  if (reload_thread_.joinable()) {
    reload_thread_.join();
  }
}

void MapManager::reloadLoop() {
  while (ros::ok() && !stop_.load()) {
    std::this_thread::sleep_for(
        std::chrono::duration<double>(reload_interval_));
    if (stop_.load() || !ros::ok()) {
      break;
    }

    std::vector<Vec3> points;
    if (!fetchMapPoints(reload_timeout_, &points)) {
      ROS_ERROR("Error reloading global map: timeout waiting for %s",
                topic_.c_str());
      continue;
    }

    replaceMap(std::move(points));
    if (reload_once_) {
      ROS_INFO("Global map loaded; one-shot reload mode is complete.");
      break;
    }
  }
}

bool MapManager::isLoaded() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return loaded_;
}

std::vector<Vec3> MapManager::cropSubmap(const Mat4& pose,
                                         double range) const {
  std::vector<Vec3> submap;
  const Vec3 center = pose.topRightCorner<3, 1>();
  if (!center.allFinite() || !std::isfinite(range)) {
    return submap;
  }

  const double radius = std::abs(range);
  const double radius_sq = radius * radius;
  std::lock_guard<std::mutex> lock(mutex_);
  if (!loaded_ || !map_cloud_ || map_cloud_->empty() || !map_tree_) {
    return submap;
  }

  std::vector<int> indices;
  std::vector<float> squared_distances;
  const double search_radius = radius + std::max(1e-4, radius * 1e-6);
  const int found = map_tree_->radiusSearch(
      toPclPoint(center), search_radius, indices, squared_distances, 0);
  if (found <= 0) {
    return submap;
  }

  // Restore original map order so downstream sampling/evaluation remains
  // deterministic even though the KD-tree is configured for unsorted search.
  std::sort(indices.begin(), indices.end());
  submap.reserve(static_cast<std::size_t>(found));
  for (const int index : indices) {
    if (index < 0 || static_cast<std::size_t>(index) >= map_cloud_->size()) {
      continue;
    }
    // radiusSearch uses the float PCL index; apply the original double
    // precision spherical gate as a final boundary check.
    const PointT& pcl_point = map_cloud_->points[static_cast<std::size_t>(index)];
    const Vec3 point(pcl_point.x, pcl_point.y, pcl_point.z);
    if ((point - center).squaredNorm() <= radius_sq) {
      submap.push_back(point);
    }
  }
  return submap;
}

}  // namespace raliloc2
