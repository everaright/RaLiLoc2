#include "raliloc2/raliloc2_common.h"
#include <pcl/common/point_tests.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
namespace raliloc2 {
PointT toPclPoint(const Vec3&p){return PointT(float(p.x()),float(p.y()),float(p.z()));}
PointCloudPtr toPclCloud(const std::vector<Vec3>&p){PointCloudPtr c(new PointCloud());c->reserve(p.size());for(const auto&x:p)c->push_back(toPclPoint(x));c->width=uint32_t(c->size());c->height=1;c->is_dense=false;return c;}
std::vector<Vec3> fromPclCloud(const PointCloud&c){std::vector<Vec3>o;o.reserve(c.size());for(const auto&p:c.points)if(pcl::isFinite(p))o.emplace_back(p.x,p.y,p.z);return o;}
std::vector<Vec3> pointCloudMsgToVec(const sensor_msgs::PointCloud2&m){PointCloud c;pcl::fromROSMsg(m,c);return fromPclCloud(c);}
sensor_msgs::PointCloud2 vecToPointCloudMsg(const std::vector<Vec3>&p,const std::string&f,const ros::Time&t){PointCloud c;c.reserve(p.size());for(const auto&x:p)c.push_back(toPclPoint(x));c.width=uint32_t(c.size());c.height=1;c.is_dense=false;sensor_msgs::PointCloud2 m;pcl::toROSMsg(c,m);m.header.frame_id=f;m.header.stamp=t;return m;}
Mat4 inverseTransform(const Mat4&T){Mat4 o=Mat4::Identity();Mat3 r=T.topLeftCorner<3,3>().transpose();o.topLeftCorner<3,3>()=r;o.topRightCorner<3,1>()=-r*T.topRightCorner<3,1>();return o;}
Vec3 transformPoint(const Vec3&p,const Mat4&T){return T.topLeftCorner<3,3>()*p+T.topRightCorner<3,1>();}
std::vector<Vec3> transformPoints(const std::vector<Vec3>&p,const Mat4&T){std::vector<Vec3>o;o.reserve(p.size());for(const auto&x:p)o.push_back(transformPoint(x,T));return o;}
Mat3 skew(const Vec3&v){Mat3 k=Mat3::Zero();k(0,1)=-v.z();k(0,2)=v.y();k(1,0)=v.z();k(1,2)=-v.x();k(2,0)=-v.y();k(2,1)=v.x();return k;}
Mat3 so3Exp(const Vec3&w){double a=w.norm();if(a<1e-12)return Mat3::Identity()+skew(w);return Eigen::AngleAxisd(a,w/a).toRotationMatrix();}
Vec3 so3Log(const Mat3&r){Eigen::AngleAxisd a(r);return a.angle()*a.axis();}
Mat4 se3Exp(const Vec6&x){Vec3 w=x.head<3>(),u=x.tail<3>();double a=w.norm();Mat3 r=Mat3::Identity(),v=Mat3::Identity();if(a<1e-12){Mat3 k=skew(w);r+=k;v+=0.5*k;}else{Mat3 k=skew(w);double a2=a*a;r=so3Exp(w);v+=((1-std::cos(a))/a2)*k+((a-std::sin(a))/(a2*a))*(k*k);}Mat4 t=Mat4::Identity();t.topLeftCorner<3,3>()=r;t.topRightCorner<3,1>()=v*u;return t;}
Vec6 se3Log(const Mat4&t){Mat3 r=t.topLeftCorner<3,3>();Vec3 p=t.topRightCorner<3,1>(),w=so3Log(r);double a=w.norm();Mat3 v=Mat3::Identity();if(a<1e-12)v+=0.5*skew(w);else{Mat3 k=skew(w);double a2=a*a;v+=((1-std::cos(a))/a2)*k+((a-std::sin(a))/(a2*a))*(k*k);}Vec6 x=Vec6::Zero();x.head<3>()=w;x.tail<3>()=v.fullPivLu().solve(p);return x;}
Mat4 interpolateTransform(const Mat4&a,const Mat4&b,double s){s=clampValue(s,0.0,1.0);if(s<=1e-6)return a;if(s>=1-1e-6)return b;return se3Exp(s*se3Log(b*inverseTransform(a)))*a;}
std::vector<Vec3> voxelDownsample(const std::vector<Vec3>&p,double s){if(s<=0||p.empty())return p;pcl::VoxelGrid<PointT>f;auto in=toPclCloud(p);PointCloud out;f.setInputCloud(in);f.setLeafSize(float(s),float(s),float(s));f.filter(out);return fromPclCloud(out);}
std::vector<Vec3> samplePoints(const std::vector<Vec3>& points,int max_points){
 if(max_points<=0||static_cast<int>(points.size())<=max_points)return points;
 const int step=std::max(1,static_cast<int>(std::ceil(double(points.size())/double(max_points))));
 std::vector<Vec3> out;out.reserve((points.size()+static_cast<std::size_t>(step)-1)/step);
 for(std::size_t i=0;i<points.size();i+=static_cast<std::size_t>(step))out.push_back(points[i]);
 return out;
}
double rotationErrorDegFromMatrix(const Mat3&r){return std::acos(clampValue((r.trace()-1)*0.5,-1.0,1.0))*180.0/M_PI;}
void evaluatePoseError(const Mat4&e,const Mat4&r,double*t,double*a){Mat4 d=inverseTransform(r)*e;*t=d.topRightCorner<3,1>().norm();*a=rotationErrorDegFromMatrix(d.topLeftCorner<3,3>());}
bool solveLinearSystem(const Eigen::MatrixXd&H,const Eigen::VectorXd&g,Eigen::VectorXd*x){Eigen::LDLT<Eigen::MatrixXd>d(H);if(d.info()==Eigen::Success){*x=d.solve(g);if(d.info()==Eigen::Success)return true;}*x=H.colPivHouseholderQr().solve(g);return true;}
} // namespace raliloc2
