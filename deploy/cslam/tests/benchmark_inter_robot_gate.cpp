#include <cslam/back_end/inter_robot_gate.h>
#include <gtsam/nonlinear/GncOptimizer.h>
#include <cslam/back_end/backend_noise.h>
#include <iostream>
using namespace cslam;
int main(int argc, char**) {
  const auto model = argc > 1 ? BackendNoise::simulation() : BackendNoise();
  using Between = gtsam::BetweenFactor<gtsam::Pose3>;
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values initial;
  auto key=[](int r,int i){return gtsam::LabeledSymbol('x','A'+r,i);};
  auto noise=gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6)<<.01,.01,.01,.1,.1,.1).finished());
  for(int r=0;r<4;++r) for(int i=0;i<500;++i) {
    gtsam::Pose3 pose(gtsam::Rot3::Rz(0.0001*i),gtsam::Point3(.25*i,2*r+2*std::sin(i*.01),0));
    initial.insert(key(r,i),pose);
    graph.emplace_shared<gtsam::Pose3AttitudeFactor>(key(r,i),gtsam::Unit3(0,0,1),
        gtsam::noiseModel::Isotropic::Sigma(2,.01),gtsam::Unit3(0,0,1));
    if(i) graph.emplace_shared<Between>(key(r,i-1),key(r,i),initial.at<gtsam::Pose3>(key(r,i-1)).between(pose),model.odometry(initial.at<gtsam::Pose3>(key(r,i-1)).between(pose).translation().norm()));
    if(i>40 && i%40==0) {
      auto measured=initial.at<gtsam::Pose3>(key(r,i-40)).between(pose);
      graph.emplace_shared<Between>(key(r,i-40),key(r,i),measured*gtsam::Pose3(gtsam::Rot3::Rz(.001),gtsam::Point3(.02,0,0)),model.closure());
    }
  }
  for(int a=0;a<4;++a) for(int b=a+1;b<4;++b) for(int i:{0,140,280,420})
    graph.emplace_shared<StampedBetweenFactor>(key(a,i),key(b,i),initial.at<gtsam::Pose3>(key(a,i)).between(initial.at<gtsam::Pose3>(key(b,i))),model.closure(),i+1);
  graph.addPrior(key(0,0),initial.at<gtsam::Pose3>(key(0,0)),noise);
  auto solve=[](const auto& graph,const auto& seed){
    gtsam::GncParams<gtsam::LevenbergMarquardtParams> params;
    gtsam::FastVector<size_t> known;
    for(size_t i=0;i<graph.size();++i) {
      auto* b=dynamic_cast<const Between*>(graph[i].get());
      if(!b || odometry_factor(*b)) known.push_back(i);
    }
    params.setKnownInliers(known);
    return gtsam::GncOptimizer<decltype(params)>(graph,seed,params).optimize();
  };
  for(int trial=0;trial<3;++trial) {
    auto start=std::chrono::steady_clock::now(); auto base=solve(graph,initial);
    auto end=std::chrono::steady_clock::now();
    double baseline=std::chrono::duration<double,std::milli>(end-start).count();
    start=std::chrono::steady_clock::now(); auto gated=gate_inter_robot_closures(graph,GateParameters::simulation());
    auto final=solve(gated.graph,gated.reference); end=std::chrono::steady_clock::now();
    double total=std::chrono::duration<double,std::milli>(end-start).count();
    std::cout<<"keyframes=2000 baseline_ms="<<baseline<<" pre_solve_ms="<<gated.pre_solve_ms<<" gated_total_ms="<<total<<" overhead="<<(total/baseline-1)*100<<"%\n";
  }
}
