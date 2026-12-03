#pragma once
#include "raliloc2/raliloc2_common.h"
namespace raliloc2 {
struct PointwiseCorrectionConfig { bool enabled=true; int k=5; double sigma=0.5; double step=0.3; };
std::vector<Vec3> pointwiseCorrectMergedPoints(const std::vector<Vec3>&,const std::vector<Vec3>&,const std::string&,const Vec2*,pcl::KdTreeFLANN<PointT>*,const PointwiseCorrectionConfig&);
}
