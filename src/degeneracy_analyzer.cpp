#include "raliloc2/degeneracy_analyzer.h"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
namespace raliloc2 {
namespace {

// Sample covariance (normalised by n-1), i.e. a per-point shape descriptor.
// Normalising matters for Eq.14: radar and LiDAR sets have very different point
// counts, and without it the fusion would just be a point-count average.
Mat3 covariance3(const std::vector<Vec3>& pts) {
  Mat3 cov = Mat3::Zero();
  if (pts.size() < 2) return cov;
  Vec3 mean = Vec3::Zero();
  for (const Vec3& p : pts) mean += p;
  mean /= static_cast<double>(pts.size());
  for (const Vec3& p : pts) {
    const Vec3 d = p - mean;
    cov += d * d.transpose();
  }
  return cov / static_cast<double>(pts.size() - 1);
}

Eigen::Matrix2d covariance2(const std::vector<Vec3>& pts) {
  Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
  if (pts.size() < 2) return cov;
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  for (const Vec3& p : pts) mean += p.head<2>();
  mean /= static_cast<double>(pts.size());
  for (const Vec3& p : pts) {
    const Eigen::Vector2d d = p.head<2>() - mean;
    cov += d * d.transpose();
  }
  return cov / static_cast<double>(pts.size() - 1);
}

}  // namespace

std::vector<Vec3> DegeneracyAnalyzer::collectMatchedLidar(
    const std::vector<Vec3>& radar_points,
    const std::vector<Vec3>& lidar_map_points,
    pcl::KdTreeFLANN<PointT>* map_tree) const {
  if (!config_.fuse_lidar_enable) return {};
  if (radar_points.empty() || lidar_map_points.size() < 3) return {};

  const std::vector<Vec3> radar_sample =
      samplePoints(radar_points, config_.feature_sample_max_points);
  if (radar_sample.empty()) return {};

  PointCloudPtr local_cloud;
  pcl::KdTreeFLANN<PointT> local_tree;
  pcl::KdTreeFLANN<PointT>* tree = map_tree;
  if (tree == nullptr) {
    local_cloud = toPclCloud(lidar_map_points);
    local_tree.setInputCloud(local_cloud);
    tree = &local_tree;
  }

  const int k = std::max(
      1, std::min(config_.fuse_match_neighbors,
                  static_cast<int>(lidar_map_points.size())));
  const double radius_sq = config_.fuse_match_radius * config_.fuse_match_radius;

  std::vector<int> indices(static_cast<std::size_t>(k));
  std::vector<float> sq_dists(static_cast<std::size_t>(k));
  // The submap is crop-limited, so a flat visited mask is cheaper than a set.
  std::vector<char> visited(lidar_map_points.size(), 0);

  std::vector<Vec3> matched;
  matched.reserve(radar_sample.size() * static_cast<std::size_t>(k));

  for (const Vec3& radar_point : radar_sample) {
    const int found =
        tree->nearestKSearch(toPclPoint(radar_point), k, indices, sq_dists);
    for (int j = 0; j < found; ++j) {
      if (static_cast<double>(sq_dists[static_cast<std::size_t>(j)]) > radius_sq) {
        continue;
      }
      const std::size_t idx = static_cast<std::size_t>(indices[static_cast<std::size_t>(j)]);
      if (idx >= lidar_map_points.size() || visited[idx] != 0) continue;
      visited[idx] = 1;
      matched.push_back(lidar_map_points[idx]);
    }
  }

  if (static_cast<int>(matched.size()) > config_.fuse_max_lidar_points) {
    matched = samplePoints(matched, config_.fuse_max_lidar_points);
  }
  return matched;
}

DegeneracyInfo DegeneracyAnalyzer::analyze(const std::vector<Vec3>& points,
                                           const Mat4* anchor_pose,
                                           const std::vector<Vec3>* lidar_points) const {
  std::vector<Vec3> pts = samplePoints(points, config_.feature_sample_max_points);
  std::vector<Vec3> lidar_pts;
  if (config_.fuse_lidar_enable && lidar_points != nullptr && !lidar_points->empty()) {
    lidar_pts = samplePoints(*lidar_points, config_.fuse_max_lidar_points);
  }

  if (anchor_pose != nullptr) {
    const Mat4 anchor_inv = inverseTransform(*anchor_pose);
    if (!pts.empty()) pts = transformPoints(pts, anchor_inv);
    if (!lidar_pts.empty()) lidar_pts = transformPoints(lidar_pts, anchor_inv);
  }

  DegeneracyInfo info;
  info.num_points = static_cast<int>(pts.size());
  if (pts.size() < 20) {
    info.eigvals = Eigen::Vector3d::Zero();
    info.ratio = std::numeric_limits<double>::infinity();
    info.spread = 0.0;
    info.axis_ratio = 0.0;
    info.ratio_2d = 0.0;
    info.num_lidar_points = 0;
    info.fuse_radar_weight = 1.0;
    info.is_degenerate = true;
    info.degen_type = "point_like";
    info.non_degen_dir = Vec2(1.0, 0.0);
    info.insufficient_support = true;
    return info;
  }

  // ---- Eq.14: fused covariance -------------------------------------------
  // Only the anisotropy ratios are taken from the fused covariance; the
  // "too few points / too small spread" gates below stay on the radar cloud.
  Mat3 cov3 = covariance3(pts);
  Eigen::Matrix2d cov2 = covariance2(pts);
  info.fuse_radar_weight = 1.0;
  info.num_lidar_points = 0;
  if (config_.fuse_lidar_enable &&
      static_cast<int>(lidar_pts.size()) >= config_.fuse_min_lidar_points) {
    const Mat3 cov3_lidar = covariance3(lidar_pts);
    const Eigen::Matrix2d cov2_lidar = covariance2(lidar_pts);
    const double omega = clampValue(config_.fuse_radar_weight, 0.0, 1.0);
    cov3 = omega * cov3 + (1.0 - omega) * cov3_lidar;
    cov2 = omega * cov2 + (1.0 - omega) * cov2_lidar;
    info.fuse_radar_weight = omega;
    info.num_lidar_points = static_cast<int>(lidar_pts.size());
  }

  Eigen::SelfAdjointEigenSolver<Mat3> eig3(cov3);
  info.eigvals = eig3.eigenvalues();
  const double small = info.eigvals(0);
  const double large = info.eigvals(2);
  info.ratio = large / std::max(small, 1e-12);

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig2(cov2);
  const Eigen::Vector2d eigvals2 = eig2.eigenvalues();
  const Eigen::Matrix2d eigvecs2 = eig2.eigenvectors();
  const double ratio_2d = eigvals2(1) / std::max(eigvals2(0), 1e-12);
  info.ratio_2d = ratio_2d;

  // Dominant horizontal direction and its axis-linearity, always reported so
  // the hysteresis layer can keep a line_like state across keyframes even when
  // this particular frame's raw verdict is different.
  const Vec2 max_dir = eigvecs2.col(1);
  const double proj_x = std::abs(max_dir.x());
  const double proj_y = std::abs(max_dir.y());
  const double proj_max = std::max(proj_x, proj_y);
  const double proj_min = std::min(proj_x, proj_y);
  const double axis_ratio = proj_max / std::max(proj_min, 1e-6);
  info.axis_ratio = axis_ratio;
  info.non_degen_dir = proj_x > proj_y ? Vec2(1.0, 0.0) : Vec2(0.0, 1.0);

  Vec3 pt_min = pts.front(), pt_max = pts.front();
  for (const Vec3& point : pts) {
    pt_min = pt_min.cwiseMin(point);
    pt_max = pt_max.cwiseMax(point);
  }
  info.spread = (pt_max - pt_min).maxCoeff();
  if (info.spread < config_.min_spread) {
    info.is_degenerate = true;
    info.degen_type = "point_like";
    info.non_degen_dir = Vec2::Zero();
    info.insufficient_support = true;
    return info;
  }
  if (info.ratio >= config_.ratio_thresh_3d &&
      ratio_2d >= config_.ratio_thresh_2d) {
    info.is_degenerate = true;
    if (axis_ratio > config_.axis_ratio_thresh) {
      info.degen_type = "line_like";
    } else {
      info.degen_type = "point_like";
      info.non_degen_dir = Vec2::Zero();
    }
    return info;
  }
  info.is_degenerate = false;
  info.degen_type = "normal";
  return info;
}

// ---------------------------------------------------------------------------
// DegeneracyTypeStabilizer
// ---------------------------------------------------------------------------
void DegeneracyTypeStabilizer::reset() {
  committed_type_.clear();
  last_axis_dir_ = Vec2::Zero();
  has_axis_dir_ = false;
}

std::string DegeneracyTypeStabilizer::decide(const DegeneracyInfo& raw) const {
  // Not enough radar support: physical verdict, no ratio discussion.
  if (raw.insufficient_support) return "point_like";

  // Hysteresis band: leaving a degenerate state needs a lower ratio than
  // entering it, so a frame sitting on the threshold no longer flips the type.
  const bool prev_degenerate =
      !committed_type_.empty() && committed_type_ != "normal";
  const double ratio_scale = prev_degenerate ? config_.exit_scale : config_.enter_scale;
  const bool degenerate_now =
      raw.ratio >= config_.ratio_thresh_3d * ratio_scale &&
      raw.ratio_2d >= config_.ratio_thresh_2d * ratio_scale;
  if (!degenerate_now) return "normal";

  const double axis_scale =
      (committed_type_ == "line_like") ? config_.axis_exit_scale : config_.axis_enter_scale;
  return (raw.axis_ratio > config_.axis_ratio_thresh * axis_scale) ? "line_like"
                                                                   : "point_like";
}

DegeneracyInfo DegeneracyTypeStabilizer::stabilize(const DegeneracyInfo& raw) {
  // Remember the dominant axis when the current frame provides one.
  if (raw.non_degen_dir.norm() > 1e-9) {
    last_axis_dir_ = raw.non_degen_dir;
    has_axis_dir_ = true;
  }
  if (!config_.enabled) return raw;

  committed_type_ = decide(raw);

  DegeneracyInfo out = raw;
  out.degen_type = committed_type_;
  out.is_degenerate = (committed_type_ != "normal");
  if (committed_type_ == "line_like") {
    out.non_degen_dir = has_axis_dir_ ? last_axis_dir_ : Vec2::Zero();
  } else {
    out.non_degen_dir = Vec2::Zero();
  }
  return out;
}
} // namespace raliloc2
