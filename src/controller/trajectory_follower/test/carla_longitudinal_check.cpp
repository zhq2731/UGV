#include <gtest/gtest.h>
#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <rosgraph_msgs/Log.h>

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <string>

#include "trajectory_follower/open_space_longitudinal_controller.hpp"

namespace tf = autoware::motion::control::trajectory_follower;

namespace
{

// 黑盒检查公开 Compute()，通过输出验证参考、方向和踏板，不访问私有状态。
std::unique_ptr<tf::OpenSpaceLongitudinalController> controller(
  const std::string &name, const std::string &mode = "carla_pedal", double preview = 0.1,
  bool calibrated = false)
{
  ros::NodeHandle parent("~"), node(parent, name);
  node.setParam("open_space_longitudinal_control_mode", mode);
  node.setParam("open_space_carla_velocity_preview_time", preview);
  node.setParam("open_space_lookahead_distance", 0.5);
  node.setParam("open_space_forward_speed_kp", 0.0);
  node.setParam("open_space_forward_speed_ki", 0.0);
  node.setParam("open_space_reverse_speed_kp", 0.0);
  node.setParam("open_space_reverse_speed_ki", 0.0);
  node.setParam("open_space_max_acceleration", 0.5);
  node.setParam("open_space_max_deceleration", 1.1);
  node.setParam("open_space_max_jerk", 0.0);
  if (calibrated) {
    node.setParam("open_space_throttle_lpf_cutoff_hz", 0.0);
    node.setParam("open_space_carla_brake_release_speed", 0.65);
    node.setParam("open_space_carla_brake_full_speed", 0.85);
    node.setParam("open_space_carla_forward_terminal_deceleration", 0.12);
    node.setParam("open_space_carla_reverse_terminal_deceleration", 0.3);
    for (const std::string direction : {"forward", "reverse"}) {
      const std::string prefix = "open_space_carla_" + direction;
      const bool forward = direction == "forward";
      node.setParam(prefix + "_throttle_speed_table", std::vector<double>{0., .5, 1.});
      node.setParam(prefix + "_throttle_hold_table",
        std::vector<double>(3, forward ? .03 : .13));
      node.setParam(prefix + "_throttle_gain", forward ? 6.3 : 7.9);
      node.setParam(prefix + "_coast_deceleration_table",
        std::vector<double>{0., forward ? .13 : .75, forward ? .26 : 1.5});
      node.setParam(prefix + "_brake_deceleration_gain", forward ? 8. : 5.3);
      node.setParam(prefix + "_brake_offset", 0.);
    }
  }
  return std::unique_ptr<tf::OpenSpaceLongitudinalController>(
    new tf::OpenSpaceLongitudinalController(node));
}

car::control::InputData deceleration(bool forward = true)
{
  car::control::InputData in;
  in.trajectory_data.is_forward_shift = forward;
  const double remaining[] = {1.0, 0.36, 0.16, 0.04, 0.01, 0.0};
  const double direction = forward ? 1.0 : -1.0;
  for (double d : remaining) {
    planning_msgs::TrajectoryPoint p;
    p.x = direction * (1.0 - d);
    p.s = 1.0 - d;
    p.v = direction * std::sqrt(d);
    p.a = -direction * 0.5;
    p.relative_time = 2.0 * (1.0 - std::sqrt(d));
    in.trajectory_data.points.push_back(p);
  }
  in.chassis_data.current_velocity = 0.5;
  in.location_data.location.pose.pose.position.x = direction * 0.75;
  return in;
}

TEST(CarlaReference, ContinuousPreviewForwardAndReverse)
{
  for (bool forward : {true, false}) {
    auto ctrl = controller(forward ? "forward" : "reverse");
    auto in = deceleration(forward);
    driver_msgs::DriveCmd cmd;
    double remaining;
    ASSERT_TRUE(ctrl->Compute(in, &cmd, &remaining));
    const double direction = forward ? 1.0 : -1.0;
    EXPECT_NEAR(cmd.velocity_target, direction * std::sqrt(0.2), 1e-8);
    EXPECT_NEAR(cmd.acc_target, -direction * 0.5, 1e-8);
    EXPECT_NEAR(remaining, 0.25, 1e-8);
  }
}

TEST(CarlaReference, NoLastHalfMeterCreepPlateau)
{
  auto ctrl = controller("terminal");
  auto in = deceleration();
  in.location_data.location.pose.pose.position.x = 0.5;
  in.chassis_data.current_velocity = 0.1;
  driver_msgs::DriveCmd cmd;
  double remaining;
  ASSERT_TRUE(ctrl->Compute(in, &cmd, &remaining));
  EXPECT_NEAR(cmd.velocity_target, 0.7, 1e-8);
  EXPECT_GT(cmd.velocity_target, 0.6);
  in.location_data.location.pose.pose.position.x = 0.97;
  in.chassis_data.current_velocity = 0.0;
  ASSERT_TRUE(ctrl->Compute(in, &cmd, &remaining));
  EXPECT_DOUBLE_EQ(cmd.velocity_target, 0.0);
  EXPECT_DOUBLE_EQ(cmd.throttle_pedal, 0.0);
  EXPECT_GT(cmd.brake_pedal, 0.0);
}

TEST(CarlaReference, DecelerationReferenceIsContinuousAcrossOverspeedThreshold)
{
  auto ctrl = controller("continuous_deceleration");
  auto in = deceleration();
  driver_msgs::DriveCmd before, after;
  double remaining;
  in.location_data.location.pose.pose.position.x = 0.7974;
  ASSERT_TRUE(ctrl->Compute(in, &before, &remaining));
  in.location_data.location.pose.pose.position.x = 0.7976;
  ASSERT_TRUE(ctrl->Compute(in, &after, &remaining));
  EXPECT_LT(std::fabs(after.velocity_target - before.velocity_target), 0.002);
  EXPECT_LT(after.velocity_target, before.velocity_target);
}

TEST(CarlaReference, UsesPointAccelerationRatherThanSpeedDifference)
{
  for (bool forward : {true, false}) {
    auto ctrl = controller(forward ? "acc_forward" : "acc_reverse");
    auto in = deceleration(forward);
    const double direction = forward ? 1.0 : -1.0;
    // 常速点故意携带不同的 a，确保控制器确实读取字段，而非由 v 差分替代。
    for (auto &p : in.trajectory_data.points) {
      p.v = direction * 0.5;
      p.a = direction * 0.25;
    }
    driver_msgs::DriveCmd cmd;
    double remaining;
    ASSERT_TRUE(ctrl->Compute(in, &cmd, &remaining));
    EXPECT_NEAR(cmd.acc_target, direction * 0.25, 1e-8);
    EXPECT_GT(cmd.throttle_pedal, 0.0);
    EXPECT_DOUBLE_EQ(cmd.brake_pedal, 0.0);
  }
}

TEST(CarlaReference, InterpolatesAccelerationAtSameReferencePosition)
{
  auto ctrl = controller("interpolate", "carla_pedal", 0.0);
  auto in = deceleration();
  in.trajectory_data.points[1].a = -0.2;
  in.trajectory_data.points[2].a = -0.4;
  driver_msgs::DriveCmd cmd;
  double remaining;
  ASSERT_TRUE(ctrl->Compute(in, &cmd, &remaining));
  EXPECT_NEAR(cmd.velocity_target, 0.5, 1e-8);
  EXPECT_NEAR(cmd.acc_target, -0.31, 1e-8);
}

TEST(CarlaReference, StartsFromZeroSpeedAndZeroAcceleration)
{
  auto ctrl = controller("start");
  auto in = deceleration();
  in.trajectory_data.points.resize(3);
  for (std::size_t i = 0; i < 3; ++i) {
    auto &p = in.trajectory_data.points[i];
    p.x = p.s = static_cast<double>(i);
    p.relative_time = static_cast<double>(i);
    p.v = i == 1 ? 0.5 : 0.0;
    p.a = i == 1 ? 0.4 : 0.0;
  }
  in.location_data.location.pose.pose.position.x = 0.0;
  in.chassis_data.current_velocity = 0.0;
  driver_msgs::DriveCmd cmd;
  double remaining;
  ASSERT_TRUE(ctrl->Compute(in, &cmd, &remaining));
  EXPECT_GT(cmd.velocity_target, 0.0);
  EXPECT_GT(cmd.acc_target, 0.0);
  EXPECT_GT(cmd.throttle_pedal, 0.0);
  EXPECT_DOUBLE_EQ(cmd.brake_pedal, 0.0);
  // 连续原地零速前缀也属于起点，不能误识别为段中停车事件。
  ctrl->Reset();
  auto duplicate = in.trajectory_data.points.front();
  duplicate.relative_time = 0.1;
  in.trajectory_data.points.insert(in.trajectory_data.points.begin() + 1, duplicate);
  ASSERT_TRUE(ctrl->Compute(in, &cmd, &remaining));
  EXPECT_GT(cmd.velocity_target, 0.0);
  EXPECT_GT(cmd.throttle_pedal, 0.0);
}

TEST(CarlaReference, StationarySteeringIsNotSkippedAndCanResume)
{
  auto ctrl = controller("stationary");
  auto in = deceleration();
  in.trajectory_data.points.resize(6);
  const double x[] = {0, 1, 2, 2, 3, 4};
  const double v[] = {0, 0.5, 0, 0, 0.5, 0};
  for (std::size_t i = 0; i < 6; ++i) {
    auto &p = in.trajectory_data.points[i];
    p.x = p.s = x[i]; p.v = v[i]; p.a = i == 4 ? 0.4 : 0.0;
    p.relative_time = static_cast<double>(i); p.kappa = i == 3 ? 0.1 : 0.0;
  }
  in.location_data.location.pose.pose.position.x = 1.99;
  in.chassis_data.current_velocity = 0.02;
  driver_msgs::DriveCmd cmd;
  double remaining, curvature;
  std::size_t end_index;
  ASSERT_TRUE(ctrl->Compute(in, &cmd, &remaining));
  EXPECT_DOUBLE_EQ(cmd.velocity_target, 0.0);
  EXPECT_GT(cmd.brake_pedal, 0.0);
  ASSERT_TRUE(ctrl->GetStationarySteeringReference(&curvature, &end_index));
  EXPECT_EQ(end_index, 3u);
  EXPECT_DOUBLE_EQ(curvature, 0.1);
  ctrl->CompleteStationarySteering();
  in.location_data.location.pose.pose.position.x = 2.0;
  in.chassis_data.current_velocity = 0.0;
  ASSERT_TRUE(ctrl->Compute(in, &cmd, &remaining));
  EXPECT_GT(cmd.velocity_target, 0.0);
  EXPECT_GT(cmd.throttle_pedal, 0.0);
}

TEST(CarlaReference, InvalidAccelerationFailsClosed)
{
  auto ctrl = controller("invalid");
  auto in = deceleration();
  in.trajectory_data.points[2].a = std::numeric_limits<double>::quiet_NaN();
  driver_msgs::DriveCmd cmd;
  double remaining;
  EXPECT_FALSE(ctrl->Compute(in, &cmd, &remaining));
}

TEST(CarlaReference, IdealAndVehicleKeepTheirExistingReference)
{
  for (const std::string mode : {"ideal_acceleration", "vehicle"}) {
    auto ctrl = controller(mode, mode);
    auto in = deceleration();
    for (auto &p : in.trajectory_data.points) {p.v = 0.5; p.a = 0.25;}
    driver_msgs::DriveCmd cmd;
    double remaining;
    ASSERT_TRUE(ctrl->Compute(in, &cmd, &remaining));
    EXPECT_NEAR(cmd.velocity_target, 0.5, 1e-8);
    if (mode == "ideal_acceleration") EXPECT_NEAR(cmd.acc_target, 0.0, 1e-8);
  }
}

TEST(CarlaPedal, LowSpeedDecelerationKeepsBrakeReleasedInBothDirections)
{
  for (bool forward : {true, false}) {
    auto ctrl = controller(forward ? "pedal_forward" : "pedal_reverse", "carla_pedal", .1, true);
    auto in = deceleration(forward);
    const double direction = forward ? 1. : -1.;
    for (auto &p : in.trajectory_data.points) {
      p.x *= 20.; p.s *= 20.; p.v = direction*.5; p.a = -direction*.1;
    }
    in.trajectory_data.points.back().v = 0.;
    in.location_data.location.pose.pose.position.x = direction*5.;
    driver_msgs::DriveCmd cmd;
    double remaining;
    ASSERT_TRUE(ctrl->Compute(in, &cmd, &remaining));
    EXPECT_NEAR(direction*cmd.acc_target, -.1, 1e-8);
    EXPECT_GT(cmd.throttle_pedal, 0.);
    EXPECT_DOUBLE_EQ(cmd.brake_pedal, 0.);
  }
}

TEST(CarlaPedal, BrakingOnlyAddsDecelerationBeyondCoasting)
{
  auto ctrl = controller("coast_compensation", "carla_pedal", .1, true);
  auto in = deceleration();
  for (auto &p : in.trajectory_data.points) {
    p.x *= 20.; p.s *= 20.; p.v = 1.; p.a = -.5;
  }
  in.trajectory_data.points.back().v = 0.;
  in.location_data.location.pose.pose.position.x = 5.;
  in.chassis_data.current_velocity = 1.;
  driver_msgs::DriveCmd cmd;
  double remaining;
  ASSERT_TRUE(ctrl->Compute(in, &cmd, &remaining));
  EXPECT_NEAR(cmd.brake_pedal, 3., 1e-8);  // (0.5 - 0.26) / 8 * 100。
  EXPECT_DOUBLE_EQ(cmd.throttle_pedal, 0.);
}

TEST(CarlaPedal, TerminalEnvelopeKeepsVelocityAndAccelerationConsistent)
{
  auto ctrl = controller("feasible_terminal", "carla_pedal", .1, true);
  auto in = deceleration();
  in.chassis_data.current_velocity = .1;
  driver_msgs::DriveCmd cmd;
  double remaining;
  ASSERT_TRUE(ctrl->Compute(in, &cmd, &remaining));
  EXPECT_NEAR(cmd.velocity_target, std::sqrt(2.*.12*.25), 1e-8);
  EXPECT_NEAR(cmd.acc_target, -.12, 1e-8);
  EXPECT_GT(cmd.throttle_pedal, 0.);
  EXPECT_DOUBLE_EQ(cmd.brake_pedal, 0.);
}

TEST(CarlaPedal, FinalStopAndDistanceProtectionStillApplyBrake)
{
  auto ctrl = controller("pedal_stop", "carla_pedal", .1, true);
  auto in = deceleration();
  driver_msgs::DriveCmd cmd;
  double remaining;
  in.location_data.location.pose.pose.position.x = .97;
  in.chassis_data.current_velocity = .02;
  ASSERT_TRUE(ctrl->Compute(in, &cmd, &remaining));
  EXPECT_GT(cmd.brake_pedal, 0.);
  EXPECT_DOUBLE_EQ(cmd.throttle_pedal, 0.);
  ctrl->Reset();
  in.location_data.location.pose.pose.position.x = .85;
  in.chassis_data.current_velocity = 1.;
  ASSERT_TRUE(ctrl->Compute(in, &cmd, &remaining));
  EXPECT_NEAR(cmd.acc_target, -1.1, 1e-8);
  EXPECT_GT(cmd.brake_pedal, 0.);
  EXPECT_DOUBLE_EQ(cmd.throttle_pedal, 0.);
}

TEST(CarlaReference, RecordedParkingReplay)
{
  ros::NodeHandle parent("~"), node(parent, "replay");
  std::string bag_file, output_file;
  parent.param<std::string>("bag_file", bag_file, "");
  parent.param<std::string>("output_file", output_file, "/tmp/carla_longitudinal_replay.csv");
  if (bag_file.empty()) {GTEST_SKIP() << "未指定录制包，跳过用户数据回放。";}
  tf::OpenSpaceLongitudinalController ctrl(node);
  rosbag::Bag bag(bag_file, rosbag::bagmode::Read);
  rosbag::View view(bag, rosbag::TopicQuery(std::vector<std::string>{
    "/trajectory", "/odomData", "/chassis", "/auto_chassis_drive_cmd", "/rosout_agg"}));
  car::control::InputData in;
  bool active = false, has_pose = false, has_chassis = false;
  std::size_t frames = 0, terminal_frames = 0, old_creep = 0, new_creep = 0;
  std::ofstream out(output_file);
  ASSERT_TRUE(out.good());
  out << "time,remaining,actual_speed,old_target,new_target,new_acc,throttle,brake\n";
  for (const auto &entry : view) {
    const auto &topic = entry.getTopic();
    if (topic == "/trajectory") {
      in.trajectory_data = *entry.instantiate<planning_msgs::TrajectoryPointArray>();
      ctrl.Reset(); active = false;
    } else if (topic == "/odomData") {
      in.location_data = *entry.instantiate<localization_msgs::Localization>(); has_pose = true;
    } else if (topic == "/chassis") {
      in.chassis_data = *entry.instantiate<driver_msgs::ChassisReport>(); has_chassis = true;
    } else if (topic == "/rosout_agg") {
      const auto log = entry.instantiate<rosgraph_msgs::Log>();
      if (log->name == "/trajectory_follower" && log->msg.find("-> EXECUTING") != std::string::npos) active = true;
      if (log->name == "/trajectory_follower" && log->msg.find("-> STRAIGHTEN_STEERING") != std::string::npos) active = false;
    } else if (active && has_pose && has_chassis && !in.trajectory_data.points.empty()) {
      const auto old = entry.instantiate<driver_msgs::DriveCmd>();
      ros::Time::setNow(entry.getTime());
      driver_msgs::DriveCmd cmd;
      double remaining;
      ASSERT_TRUE(ctrl.Compute(in, &cmd, &remaining));
      EXPECT_TRUE(std::isfinite(cmd.acc_target));
      EXPECT_LE(std::fabs(cmd.acc_target), 1.1 + 1e-6);
      out << std::setprecision(12) << entry.getTime().toSec() << ',' << remaining << ','
        << in.chassis_data.current_velocity << ',' << old->velocity_target << ','
        << cmd.velocity_target << ',' << cmd.acc_target << ',' << cmd.throttle_pedal << ',' << cmd.brake_pedal << '\n';
      ++frames;
      if (remaining > 0.2 && remaining < 0.6) {
        ++terminal_frames;
        if (std::fabs(old->velocity_target) < 0.1) ++old_creep;
        if (std::fabs(cmd.velocity_target) < 0.1) ++new_creep;
      }
    }
  }
  EXPECT_GT(frames, 100u);
  EXPECT_GT(terminal_frames, 20u);
  EXPECT_GT(old_creep, 20u);
  EXPECT_EQ(new_creep, 0u);
  std::cout << "REPLAY frames=" << frames << " old_creep=" << old_creep
    << " new_creep=" << new_creep << " output=" << output_file << std::endl;
}

}  // namespace

int main(int argc, char **argv)
{
  // 即使手动误运行，也不允许在用户当前的 11311 Master 上写测试参数。
  const char *master = std::getenv("ROS_MASTER_URI");
  if (!master || std::string(master).find(":11311") != std::string::npos) {
    std::cerr << "请通过 rostest 使用独立 ROS Master。" << std::endl;
    return 2;
  }
  ros::init(argc, argv, "carla_longitudinal_check");
  testing::InitGoogleTest(&argc, argv);
  ros::Time::setNow(ros::Time(100));
  return RUN_ALL_TESTS();
}
