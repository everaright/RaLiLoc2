#pragma once

// NOTE: this is the authoritative declaration of MapManager. It used to live in
// src/raliloc2/map_manager.h (included ahead of include/ because -I src came
// first), which made the copy here dead code. The duplicate in src/ is now
// unreachable and this file is the single source of truth.

#include "raliloc2/raliloc2_common.h"

#include <atomic>
#include <memory>
#include <mutex>
#include <thread>

#include <ros/ros.h>

namespace raliloc2 {

class MapManager {
 public:
  MapManager() = default;
  ~MapManager();

  void configure(ros::NodeHandle& nh, const std::string& topic,
                 double interval, double timeout, bool reload_once = false);
  bool loadMap(double timeout = 30.0);
  void startReloadIfEnabled(bool enabled);
  void shutdown();

  bool isLoaded() const;
  std::vector<Vec3> cropSubmap(const Mat4& pose, double range) const;

 private:
  bool fetchMapPoints(double timeout, std::vector<Vec3>* points);
  void replaceMap(std::vector<Vec3> points);
  void reloadLoop();

  ros::NodeHandle nh_;
  std::string topic_;
  double reload_interval_ = 10.0;
  double reload_timeout_ = 5.0;
  bool reload_once_ = false;

  mutable std::mutex mutex_;
  PointCloudPtr map_cloud_;
  std::unique_ptr<pcl::KdTreeFLANN<PointT>> map_tree_;
  bool loaded_ = false;

  std::thread reload_thread_;
  std::atomic<bool> stop_{false};
};

}  // namespace raliloc2
