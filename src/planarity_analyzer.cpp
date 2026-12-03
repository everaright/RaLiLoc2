#include "raliloc2/planarity_analyzer.h"
#include <Eigen/Eigenvalues>
namespace raliloc2 {
void estimateNormalsAndPlanarity(const std::vector<Vec3>& points,
                                 double /*radius*/,
                                 int min_neighbors,
                                 int max_neighbors,
                                 std::vector<Vec3>* normals,
                                 std::vector<double>* planarity,
                                 Mat3Vector* covariances,
                                 PointCloudPtr input_cloud,
                                 pcl::KdTreeFLANN<PointT>* input_tree) {
  normals->assign(points.size(), Vec3::Zero());
  planarity->assign(points.size(), 0.0);
  if (covariances != nullptr) {
    covariances->assign(points.size(), Mat3::Zero());
  }

  if (points.size() < 3) {
    return;
  }

  int k = std::max(3, std::min(min_neighbors + 10, max_neighbors));
  k = std::min(k, static_cast<int>(points.size()));

  // Reuse the map cloud/index when the caller will also run ICP on this exact
  // downsampled map. Otherwise keep the standalone fallback behavior.
  PointCloudPtr cloud = input_cloud;
  if (!cloud) {
    cloud = toPclCloud(points);
  }
  pcl::KdTreeFLANN<PointT> local_tree;
  pcl::KdTreeFLANN<PointT>* tree = input_tree;
  if (tree == nullptr) {
    local_tree.setInputCloud(cloud);
    tree = &local_tree;
  }

  std::vector<int> knn_indices(k);
  std::vector<float> knn_sq_dists(k);

  for (std::size_t i = 0; i < points.size(); ++i) {
    if (tree->nearestKSearch(cloud->points[i], k, knn_indices, knn_sq_dists) <= 0) {
      continue;
    }

    Vec3 center = Vec3::Zero();
    for (int idx : knn_indices) {
      center += points[static_cast<std::size_t>(idx)];
    }
    center /= static_cast<double>(k);

    Mat3 cov = Mat3::Zero();
    for (int idx : knn_indices) {
      const Vec3 diff = points[static_cast<std::size_t>(idx)] - center;
      cov += diff * diff.transpose();
    }
    cov /= static_cast<double>(std::max(1, k - 1));

    const Eigen::SelfAdjointEigenSolver<Mat3> solver(cov);
    if (solver.info() != Eigen::Success) {
      continue;
    }

    const Eigen::Vector3d eigvals = solver.eigenvalues();
    if (covariances != nullptr) {
      covariances->at(i) = cov;
    }
    normals->at(i) = solver.eigenvectors().col(0);
    const double denom = eigvals(2) + 1e-12;
    planarity->at(i) = clampValue((eigvals(1) - eigvals(0)) / denom, 0.0, 1.0);
  }
}



void estimateLocalCovariances(const std::vector<Vec3>& points,
                              int requested_neighbors,
                              Mat3Vector* covariances,
                              std::vector<double>* geometry_quality) {
  if (covariances == nullptr || geometry_quality == nullptr) {
    return;
  }
  covariances->assign(points.size(), Mat3::Zero());
  geometry_quality->assign(points.size(), 0.0);
  if (points.size() < 3) {
    return;
  }

  const int k = std::max(3, std::min(
      requested_neighbors, static_cast<int>(points.size())));
  PointCloudPtr cloud = toPclCloud(points);
  pcl::KdTreeFLANN<PointT> tree;
  tree.setInputCloud(cloud);
  std::vector<int> indices(static_cast<std::size_t>(k));
  std::vector<float> squared_distances(static_cast<std::size_t>(k));

  for (std::size_t i = 0; i < points.size(); ++i) {
    if (!points[i].allFinite()) {
      continue;
    }
    const int found = tree.nearestKSearch(
        cloud->points[i], k, indices, squared_distances);
    if (found < 3) {
      continue;
    }

    Vec3 mean = Vec3::Zero();
    bool valid_indices = true;
    for (int j = 0; j < found; ++j) {
      const int index = indices[static_cast<std::size_t>(j)];
      if (index < 0 || static_cast<std::size_t>(index) >= points.size()) {
        valid_indices = false;
        break;
      }
      mean += points[static_cast<std::size_t>(index)];
    }
    if (!valid_indices) {
      continue;
    }
    mean /= static_cast<double>(found);

    Mat3 covariance = Mat3::Zero();
    for (int j = 0; j < found; ++j) {
      const Vec3 delta =
          points[static_cast<std::size_t>(indices[static_cast<std::size_t>(j)])] - mean;
      covariance.noalias() += delta * delta.transpose();
    }
    covariance /= static_cast<double>(std::max(1, found - 1));
    covariance = 0.5 * (covariance + covariance.transpose());
    if (!covariance.allFinite()) {
      continue;
    }

    const Eigen::SelfAdjointEigenSolver<Mat3> solver(covariance);
    if (solver.info() != Eigen::Success) {
      continue;
    }
    const Vec3 eigenvalues = solver.eigenvalues();
    const double largest = eigenvalues.maxCoeff();
    if (!eigenvalues.allFinite() || !std::isfinite(largest) ||
        largest <= 1e-10) {
      continue;
    }

    // Both planar and line-like neighborhoods can carry useful structure.
    // Isotropic neighborhoods remain usable but start with lower confidence.
    const double anisotropy = clampValue(
        (eigenvalues(2) - eigenvalues(0)) / (largest + 1e-12), 0.0, 1.0);
    const double support = clampValue(
        static_cast<double>(found - 2) /
            static_cast<double>(std::max(1, k - 2)),
        0.0, 1.0);
    covariances->at(i) = covariance;
    geometry_quality->at(i) =
        clampValue(support * (0.5 + 0.5 * anisotropy), 0.0, 1.0);
  }
}


void estimateLocalPlanarity(const std::vector<Vec3>& points,
                            int requested_neighbors,
                            std::vector<double>* planarity) {
  if (planarity == nullptr) {
    return;
  }
  planarity->assign(points.size(), -1.0);
  const int k = std::max(3, requested_neighbors);
  if (points.size() < static_cast<std::size_t>(k)) {
    return;
  }

  PointCloudPtr cloud = toPclCloud(points);
  if (!cloud || cloud->size() != points.size()) {
    return;
  }
  pcl::KdTreeFLANN<PointT> tree;
  tree.setInputCloud(cloud);

  std::vector<int> indices(static_cast<std::size_t>(k));
  std::vector<float> squared_distances(static_cast<std::size_t>(k));
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (!points[i].allFinite()) {
      continue;
    }
    const int found = tree.nearestKSearch(
        cloud->points[i], k, indices, squared_distances);
    if (found != k) {
      continue;
    }

    Vec3 mean = Vec3::Zero();
    bool valid_indices = true;
    for (int j = 0; j < found; ++j) {
      const int index = indices[static_cast<std::size_t>(j)];
      if (index < 0 || static_cast<std::size_t>(index) >= points.size() ||
          !points[static_cast<std::size_t>(index)].allFinite()) {
        valid_indices = false;
        break;
      }
      mean += points[static_cast<std::size_t>(index)];
    }
    if (!valid_indices) {
      continue;
    }
    mean /= static_cast<double>(found);

    Mat3 covariance = Mat3::Zero();
    for (int j = 0; j < found; ++j) {
      const Vec3 delta =
          points[static_cast<std::size_t>(indices[static_cast<std::size_t>(j)])] -
          mean;
      covariance.noalias() += delta * delta.transpose();
    }
    covariance /= static_cast<double>(std::max(1, found - 1));
    covariance = 0.5 * (covariance + covariance.transpose());
    if (!covariance.allFinite()) {
      continue;
    }

    const Eigen::SelfAdjointEigenSolver<Mat3> solver(covariance);
    if (solver.info() != Eigen::Success) {
      continue;
    }
    const Vec3 eigenvalues = solver.eigenvalues();
    const double largest = eigenvalues(2);
    if (!eigenvalues.allFinite() || !std::isfinite(largest) ||
        largest <= 1e-10) {
      continue;
    }

    // Same planarity definition as the LiDAR map side:
    // (lambda_2 - lambda_1) / lambda_3.
    planarity->at(i) = clampValue(
        (eigenvalues(1) - eigenvalues(0)) / (largest + 1e-12),
        0.0, 1.0);
  }
}

}
