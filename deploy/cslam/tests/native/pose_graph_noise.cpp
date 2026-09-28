#include <cslam/back_end/decentralized_pgo.h>
#include <algorithm>
#include <cassert>
#include <iostream>

using namespace cslam;

std::shared_ptr<rclcpp::Node> make_node(bool simulation) {
  auto node = std::make_shared<rclcpp::Node>("noise_test", "/r0", rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("backend.use_simulation_model", simulation)}));
  node->declare_parameter<int>("max_nb_robots", 2);
  node->declare_parameter<int>("robot_id", 0);
  node->declare_parameter<int64_t>("swarmdeck.map_epoch", 0);
  node->declare_parameter<std::string>("swarmdeck.epoch_state_path", "");
  node->declare_parameter<std::string>("swarmdeck.mission_id", "native-test");
  node->declare_parameter<int>("backend.pose_graph_optimization_start_period_ms", 100000);
  node->declare_parameter<int>("backend.pose_graph_optimization_loop_period_ms", 100000);
  node->declare_parameter<int>("backend.max_waiting_time_sec", 100);
  node->declare_parameter<bool>("backend.enable_broadcast_tf_frames", false);
  node->declare_parameter<double>("backend.upright_prior_sigma_rad", 0.01);
  node->declare_parameter<double>("neighbor_management.heartbeat_period_sec", 100.0);
  node->declare_parameter<bool>("evaluation.enable_logs", false);
  node->declare_parameter<std::string>("evaluation.log_folder", "");
  node->declare_parameter<bool>("evaluation.enable_gps_recording", false);
  node->declare_parameter<bool>("evaluation.enable_simulated_rendezvous", false);
  node->declare_parameter<std::string>("evaluation.rendezvous_schedule_file", "");
  node->declare_parameter<bool>("evaluation.enable_pose_timestamps_recording", false);
  node->declare_parameter<bool>("visualization.enable", false);
  node->declare_parameter<int>("visualization.publishing_period_ms", 100000);
  return node;
}

int main(int argc, char** argv) {
  rclcpp::init(argc,argv);
  for (bool simulation : {false,true}) {
    auto node=make_node(simulation);
    DecentralizedPGO manager(node);
    for(int i=0;i<3;++i) {
      auto msg=std::make_shared<cslam_common_interfaces::msg::KeyframeOdom>();
      manager.epochs_->stamp(*msg);
      msg->id=i;
      msg->odom.pose.pose=gtsam_pose_to_msg(gtsam::Pose3(gtsam::Rot3(),gtsam::Point3(.25*i,0,0)));
      manager.odometry_callback(msg);
    }
    auto wire=gtsam_factors_to_msg(manager.pose_graph_);
    assert(wire.size()==2);
    std::cout << "simulation=" << simulation << " sigma=" << wire[0].noise_std[3] << std::endl;
    assert(std::abs(wire[0].noise_std[3]-(simulation ? .007 : .1))<1e-8);
    auto closure=std::make_shared<cslam_common_interfaces::msg::IntraRobotLoopClosure>();
    manager.epochs_->stamp(*closure); closure->success=true;
    closure->keyframe0_id=0; closure->keyframe1_id=2;
    closure->transform=gtsam_pose_to_transform_msg(gtsam::Pose3());
    manager.intra_robot_loop_closure_callback(closure);
    wire=gtsam_factors_to_msg(manager.pose_graph_);
    assert(std::abs(wire.back().noise_std[3]-(simulation ? .4 : .1))<1e-8);
    auto inter=std::make_shared<cslam_common_interfaces::msg::InterRobotLoopClosure>();
    manager.epochs_->stamp(*inter); inter->success=true;
    inter->robot0_id=0; inter->robot1_id=1;
    inter->stamp_ns=12345;
    inter->transform=gtsam_pose_to_transform_msg(gtsam::Pose3());
    manager.inter_robot_loop_closure_callback(inter);
    const auto& factor=manager.inter_robot_loop_closures_.at({0,1}).back();
    assert(std::abs(factor.noiseModel()->sigmas()(3)-(simulation ? .4 : .1))<1e-8);
    assert(factor.stamp_ns==12345);
  }
  rclcpp::shutdown();
  std::cout<<"Production odometry, intra/inter closure noise and wire sigmas passed\n";
}
