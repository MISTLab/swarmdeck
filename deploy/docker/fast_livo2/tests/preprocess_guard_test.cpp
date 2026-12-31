#include "preprocess.h"
#include <cassert>
#include <limits>
#include <iostream>

static sensor_msgs::PointCloud2::ConstSharedPtr message(std::initializer_list<std::pair<float,uint32_t>> values) {
  pcl::PointCloud<ouster_ros::Point> cloud;
  for (auto v : values) {
    ouster_ros::Point p{}; p.x=v.first; p.y=1; p.z=1; p.t=v.second;
    p.intensity=2; p.ring=0; cloud.push_back(p);
  }
  cloud.is_dense=false;
  auto out=std::make_shared<sensor_msgs::PointCloud2>(); pcl::toROSMsg(cloud,*out); return out;
}
int main() {
  Preprocess pre; pre.set(false,OUST64,0.5,1); pre.blind_sqr=0.25;
  pre.max_ouster_point_time_s=0.12;
  PointCloudXYZI::Ptr out(new PointCloudXYZI());
  auto normal=message({{1,0},{2,99900000},{3,50000000}});
  pre.process(normal,out); assert(out->size()==3);
  assert(out->points[0].curvature==0 && out->points[1].curvature>99.8 && out->points[2].curvature==50);
  assert(out->points[0].x==1 && out->points[1].x==2 && out->points[2].x==3);
  const float nan=std::numeric_limits<float>::quiet_NaN();
  pre.process(message({{1,0},{nan,40000000},{2,99900000}}),out);
  assert(out->size()==2 && out->points.back().curvature>99.8);
  pre.process(message({{1,0},{2,120000000}}),out); assert(out->size()==2);
  pre.process(message({{1,0},{2,120000001}}),out); assert(out->empty());
  pre.process(message({{1,0},{nan,1558004582},{2,99900000}}),out); assert(out->empty());
  pre.process(message({{nan,0},{nan,99900000}}),out); assert(out->empty());
  pre.process(normal,out); assert(out->size()==3); // rejected input leaves no stale points
  pre.max_ouster_point_time_s=0.0;
  pre.process(message({{1,0},{2,1558004582}}),out); assert(out->size()==2);
  std::cout << "PASS: valid point/order/time preservation; NaN removal; bound inclusive; abnormal/all-invalid rejection; recovery; default disabled\n";
}
