#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <sensor_msgs/PointCloud2.h>
#include <ros/time.h>
namespace raliloc2 {
using Mat3=Eigen::Matrix3d; using Mat4=Eigen::Matrix4d;
using Mat3Vector=std::vector<Mat3, Eigen::aligned_allocator<Mat3>>;
using Vec2=Eigen::Vector2d; using Vec3=Eigen::Vector3d;
using Vec6=Eigen::Matrix<double,6,1>; using PointT=pcl::PointXYZ;
using PointCloud=pcl::PointCloud<PointT>; using PointCloudPtr=PointCloud::Ptr;
template<class T> inline T clampValue(const T& v,const T& lo,const T& hi){return std::max(lo,std::min(v,hi));}
struct AlignmentMetrics { double rmse=999.0; int num_matched=0; int num_total=0; double match_ratio=0.0; };
struct DegeneracyInfo {
  int num_points=0;                 // 参与判据的毫米波点数（融合不改变此计数）
  int num_lidar_points=0;           // 参与融合的、被毫米波匹配到的激光点数
  double fuse_radar_weight=1.0;     // 实际使用的融合权重 omega（1.0 表示退化为纯毫米波）
  Eigen::Vector3d eigvals=Eigen::Vector3d::Zero();
  double ratio=std::numeric_limits<double>::infinity();
  double spread=0.0;
  double ratio_2d=0.0;
  double axis_ratio=0.0;
  bool is_degenerate=true;
  std::string degen_type="point_like";
  Vec2 non_degen_dir=Vec2(1.0,0.0);
  // 点太少 / 展布太小这类"物理上就没有支撑"的情况：不参与滞回的阈值讨论，
  // 直接判 point_like。
  bool insufficient_support=false;
};
struct Candidate { std::string label; Mat4 T_delta=Mat4::Identity(); Mat4 pose=Mat4::Identity(); AlignmentMetrics metrics; };
PointT toPclPoint(const Vec3&); PointCloudPtr toPclCloud(const std::vector<Vec3>&);
std::vector<Vec3> fromPclCloud(const PointCloud&);
std::vector<Vec3> pointCloudMsgToVec(const sensor_msgs::PointCloud2&);
sensor_msgs::PointCloud2 vecToPointCloudMsg(const std::vector<Vec3>&,const std::string&,const ros::Time&);
Mat4 inverseTransform(const Mat4&); Vec3 transformPoint(const Vec3&,const Mat4&);
std::vector<Vec3> transformPoints(const std::vector<Vec3>&,const Mat4&);
Mat3 skew(const Vec3&); Mat3 so3Exp(const Vec3&); Vec3 so3Log(const Mat3&);
Mat4 se3Exp(const Vec6&); Vec6 se3Log(const Mat4&); Mat4 interpolateTransform(const Mat4&,const Mat4&,double);
std::vector<Vec3> voxelDownsample(const std::vector<Vec3>&,double);
std::vector<Vec3> samplePoints(const std::vector<Vec3>&, int);
double rotationErrorDegFromMatrix(const Mat3&);
void evaluatePoseError(const Mat4&,const Mat4&,double*,double*);
bool solveLinearSystem(const Eigen::MatrixXd&,const Eigen::VectorXd&,Eigen::VectorXd*);
} // namespace raliloc2
