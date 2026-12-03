#pragma once
#include "raliloc2/raliloc2_common.h"
namespace raliloc2 {
void estimateNormalsAndPlanarity(const std::vector<Vec3>&, double, int, int,
                                std::vector<Vec3>*, std::vector<double>*, Mat3Vector*,
                                PointCloudPtr, pcl::KdTreeFLANN<PointT>*);
// Estimate one KNN-PCA covariance per point. geometry_quality is a bounded
// support/shape score used only to control confidence in radar covariances.
void estimateLocalCovariances(const std::vector<Vec3>&, int, Mat3Vector*,
                              std::vector<double>* geometry_quality);
// Estimate PCA planarity for each source point from exactly K nearest radar
// points (the query point is included, matching estimateLocalCovariances).
// Invalid/unsupported neighborhoods are marked with a negative planarity.
void estimateLocalPlanarity(const std::vector<Vec3>&, int,
                            std::vector<double>* planarity);
}
