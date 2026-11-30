#include "trajectory_follower/open_space_longitudinal_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace autoware
{
namespace motion
{
namespace control
{
namespace trajectory_follower
{
namespace
{

double clampValue(double value, double lower, double upper)
{
  return std::max(lower, std::min(value, upper));
}

double pointDistance(
  const planning_msgs::TrajectoryPoint &first,
  const planning_msgs::TrajectoryPoint &second)
{
  return std::hypot(second.x - first.x, second.y - first.y);
}

double jerkLimitedStoppingDistance(
  double speed, double acceleration, double max_deceleration, double max_jerk,
  double target_speed = 0.0)
{
  // 从当前加速度开始建立制动，包含减速度爬升和恒减速度两段。
  speed = std::fabs(speed);
  if (speed <= target_speed + 1.0e-6) {
    return 0.0;
  }
  if (max_jerk <= 1.0e-6) {
    return (speed * speed - target_speed * target_speed) / (2.0 * max_deceleration);
  }

  acceleration = std::max(-max_deceleration, acceleration);
  const double jerk_ramp_time = (acceleration + max_deceleration) / max_jerk;
  const double stop_time = (acceleration +
    std::sqrt(acceleration * acceleration + 2.0 * max_jerk * (speed - target_speed))) / max_jerk;
  if (stop_time <= jerk_ramp_time) {
    return speed * stop_time + 0.5 * acceleration * stop_time * stop_time -
      max_jerk * stop_time * stop_time * stop_time / 6.0;
  }

  const double speed_after_ramp = speed + acceleration * jerk_ramp_time -
    0.5 * max_jerk * jerk_ramp_time * jerk_ramp_time;
  const double ramp_distance =
    speed * jerk_ramp_time + 0.5 * acceleration * jerk_ramp_time * jerk_ramp_time -
    max_jerk * jerk_ramp_time * jerk_ramp_time * jerk_ramp_time / 6.0;
  return ramp_distance +
    (speed_after_ramp * speed_after_ramp - target_speed * target_speed) /
    (2.0 * max_deceleration);
}

bool validTable(const std::vector<double> &x, const std::vector<double> &y)
{
  if (x.size() < 2 || x.size() != y.size()) return false;
  for (std::size_t i = 0; i < x.size(); ++i) {
    if (!std::isfinite(x[i]) || !std::isfinite(y[i]) || x[i] < 0.0 || y[i] < 0.0 ||
      (i > 0 && x[i] <= x[i - 1])) return false;
  }
  return true;
}

double tableValue(const std::vector<double> &x, const std::vector<double> &y, double value)
{
  if (value <= x.front()) return y.front();
  if (value >= x.back()) return y.back();
  const std::size_t end = std::upper_bound(x.begin(), x.end(), value) - x.begin();
  const double ratio = (value - x[end - 1]) / (x[end] - x[end - 1]);
  return y[end - 1] + ratio * (y[end] - y[end - 1]);
}

}  // namespace

OpenSpaceLongitudinalController::OpenSpaceLongitudinalController(
  const ros::NodeHandle &node)
{
  // 仿真/实车输出方式由泊车纵控内部读取，控制节点只负责场景门控。
  std::string output_mode;
  node.param<std::string>(
    "open_space_longitudinal_control_mode", output_mode, "disabled");
  output_mode_ = parseOutputMode(output_mode);

  node.param<double>(
    "open_space_lookahead_distance", lookahead_distance_, 0.5);
  node.param<double>(
    "open_space_carla_velocity_preview_time", carla_velocity_preview_time_, 0.1);
  node.param<double>(
    "open_space_throttle_lpf_cutoff_hz", throttle_lpf_cutoff_hz_, 5.0);
  node.param<double>(
    "open_space_forward_speed_kp", forward_speed_kp_, 1.5);
  node.param<double>(
    "open_space_forward_speed_ki", forward_speed_ki_, 0.0);
  node.param<double>(
    "open_space_reverse_speed_kp", reverse_speed_kp_, 1.5);
  node.param<double>(
    "open_space_reverse_speed_ki", reverse_speed_ki_, 0.0);
  node.param<double>(
    "open_space_speed_integral_limit", speed_integral_limit_, 0.5);
  node.param<double>(
    "open_space_max_acceleration", max_acceleration_, 0.5);
  node.param<double>(
    "open_space_max_deceleration", max_deceleration_, 1.0);
  node.param<double>(
    "open_space_max_jerk", max_jerk_, 2.0);
  node.param<double>(
    "open_space_longitudinal_control_period", nominal_control_period_, 0.02);
  node.param<double>(
    "open_space_standstill_deceleration",
    vehicle_standstill_deceleration_, 0.9);
  // 前进/倒车分别标定：油门使用速度保持表及动态增益，制动只补足滑行
  // 基线之外的减速度。低速非线性制动区另由速度范围与末端包络处理。
  node.param<double>(
    "open_space_carla_forward_throttle_acceleration_gain",
    carla_forward_throttle_acceleration_gain_, 3.0);
  node.param<double>(
    "open_space_carla_reverse_throttle_acceleration_gain",
    carla_reverse_throttle_acceleration_gain_, 3.0);
  node.param<double>(
    "open_space_carla_forward_throttle_offset",
    carla_forward_throttle_offset_, 0.15);
  node.param<double>(
    "open_space_carla_reverse_throttle_offset",
    carla_reverse_throttle_offset_, 0.15);
  node.param<double>(
    "open_space_carla_forward_brake_deceleration_gain",
    carla_forward_brake_deceleration_gain_, 6.0);
  node.param<double>(
    "open_space_carla_reverse_brake_deceleration_gain",
    carla_reverse_brake_deceleration_gain_, 6.0);
  node.param<double>(
    "open_space_carla_forward_brake_offset",
    carla_forward_brake_offset_, 0.15);
  node.param<double>(
    "open_space_carla_reverse_brake_offset",
    carla_reverse_brake_offset_, 0.15);
  node.param<double>("open_space_carla_brake_release_speed", carla_brake_release_speed_, 0.0);
  node.param<double>("open_space_carla_brake_full_speed", carla_brake_full_speed_, 0.0);
  node.param<double>("open_space_carla_forward_terminal_deceleration",
    carla_forward_terminal_deceleration_, max_deceleration_);
  node.param<double>("open_space_carla_reverse_terminal_deceleration",
    carla_reverse_terminal_deceleration_, max_deceleration_);
  node.param<double>(
    "open_space_carla_stop_brake_pedal",
    carla_stop_brake_pedal_, 20.0);
  node.param<double>(
    "open_space_stop_speed_tolerance", stop_speed_tolerance_, 0.05);
  node.param<double>(
    "open_space_carla_reverse_coast_deceleration",
    reverse_coast_deceleration_, 1.8);
  node.param<double>(
    "open_space_carla_forward_stop_deceleration",
    forward_stop_deceleration_, 1.1);
  // 2D 油门标定表：T(v,a)=T_hold(v)+a/G。读取失败或尺寸不一致时回退仿射模型。
  node.getParam(
    "open_space_carla_forward_throttle_speed_table",
    forward_throttle_speed_table_);
  node.getParam(
    "open_space_carla_forward_throttle_hold_table",
    forward_throttle_hold_table_);
  node.getParam(
    "open_space_carla_reverse_throttle_speed_table",
    reverse_throttle_speed_table_);
  node.getParam(
    "open_space_carla_reverse_throttle_hold_table",
    reverse_throttle_hold_table_);
  node.getParam("open_space_carla_forward_coast_deceleration_table",
    forward_coast_deceleration_table_);
  node.getParam("open_space_carla_reverse_coast_deceleration_table",
    reverse_coast_deceleration_table_);
  node.param<double>(
    "open_space_carla_forward_throttle_gain",
    forward_throttle_gain_, 8.0);
  node.param<double>(
    "open_space_carla_reverse_throttle_gain",
    reverse_throttle_gain_, 5.75);
  if (!validTable(forward_throttle_speed_table_, forward_throttle_hold_table_)) {
    forward_throttle_speed_table_.clear();
    forward_throttle_hold_table_.clear();
  }
  if (!validTable(reverse_throttle_speed_table_, reverse_throttle_hold_table_)) {
    reverse_throttle_speed_table_.clear();
    reverse_throttle_hold_table_.clear();
  }

  lookahead_distance_ = std::max(0.0, lookahead_distance_);
  carla_velocity_preview_time_ = std::isfinite(carla_velocity_preview_time_) ?
    std::max(0.0, carla_velocity_preview_time_) : 0.1;
  speed_integral_limit_ = std::max(0.0, speed_integral_limit_);
  max_acceleration_ = std::max(1.0e-3, max_acceleration_);
  max_deceleration_ = std::max(1.0e-3, max_deceleration_);
  max_jerk_ = std::max(0.0, max_jerk_);
  nominal_control_period_ = std::max(1.0e-3, nominal_control_period_);
  carla_forward_throttle_acceleration_gain_ =
    std::max(1.0e-3, carla_forward_throttle_acceleration_gain_);
  carla_reverse_throttle_acceleration_gain_ =
    std::max(1.0e-3, carla_reverse_throttle_acceleration_gain_);
  carla_forward_throttle_offset_ =
    std::max(0.0, carla_forward_throttle_offset_);
  carla_reverse_throttle_offset_ =
    std::max(0.0, carla_reverse_throttle_offset_);
  carla_forward_brake_deceleration_gain_ =
    std::max(1.0e-3, carla_forward_brake_deceleration_gain_);
  carla_reverse_brake_deceleration_gain_ =
    std::max(1.0e-3, carla_reverse_brake_deceleration_gain_);
  if (!validTable(forward_throttle_speed_table_, forward_coast_deceleration_table_)) {
    forward_coast_deceleration_table_.clear();
  }
  if (!validTable(reverse_throttle_speed_table_, reverse_coast_deceleration_table_)) {
    reverse_coast_deceleration_table_.clear();
  }
  carla_brake_release_speed_ = std::max(0.0, carla_brake_release_speed_);
  carla_brake_full_speed_ = std::max(carla_brake_release_speed_ + 1.0e-3,
    carla_brake_full_speed_);
  carla_forward_terminal_deceleration_ = clampValue(
    carla_forward_terminal_deceleration_, 0.01, max_deceleration_);
  carla_reverse_terminal_deceleration_ = clampValue(
    carla_reverse_terminal_deceleration_, 0.01, max_deceleration_);
  carla_stop_brake_pedal_ =
    clampValue(carla_stop_brake_pedal_, 0.0, 100.0);
  stop_speed_tolerance_ = std::max(0.0, stop_speed_tolerance_);
  reverse_coast_deceleration_ = std::max(0.1, reverse_coast_deceleration_);
  forward_stop_deceleration_ = std::max(0.1, forward_stop_deceleration_);

  // 公共泊车速度环只生成加速度参考，车型层只负责油门和 XBR 映射。
  if (output_mode_ == OutputMode::VEHICLE) {
    vehicle_controller_.reset(new ZhitoParkingLongitudinalController(
      node, max_deceleration_, vehicle_standstill_deceleration_,
      stop_speed_tolerance_));
  }

  ROS_INFO_STREAM("[open_space_lon] output mode: "
    << outputModeName(output_mode_));
}

bool OpenSpaceLongitudinalController::Compute(
  const car::control::InputData &input,
  driver_msgs::DriveCmd *command,
  double *remaining_distance)
{
  if (command == nullptr || remaining_distance == nullptr) {
    return false;
  }

  *command = driver_msgs::DriveCmd();
  *remaining_distance = 0.0;
  // 三种后端共享轨迹和车辆输入，未实现的后端返回false，由控制节点安全制动。
  switch (output_mode_) {
    case OutputMode::IDEAL_ACCELERATION:
      return computeIdealAccelerationCommand(
        input, command, remaining_distance);
    case OutputMode::CARLA_PEDAL:
      return computeCarlaPedalCommand(input, command, remaining_distance);
    case OutputMode::VEHICLE:
      return computeVehicleCommand(input, command, remaining_distance);
    case OutputMode::DISABLED:
      return false;
  }
  return false;
}

void OpenSpaceLongitudinalController::Reset()
{
  // 新轨迹不能继承上一段的匹配进度、积分量和加速度历史。
  progress_index_ = 0;
  stationary_steering_active_ = false;
  stationary_steering_end_ = 0;
  completed_stationary_end_ = 0;
  speed_error_integral_ = 0.0;
  previous_acceleration_command_ = 0.0;
  previous_compute_time_ = ros::Time(0);
  throttle_lpf_valid_ = false;
  if (vehicle_controller_) {
    vehicle_controller_->Reset();
  }
}

bool OpenSpaceLongitudinalController::GetStationarySteeringReference(
  double *curvature, std::size_t *end_index) const
{
  if (!stationary_steering_active_) return false;
  *curvature = stationary_steering_curvature_;
  *end_index = stationary_steering_end_;
  return true;
}

void OpenSpaceLongitudinalController::CompleteStationarySteering()
{
  stationary_steering_active_ = false;
  completed_stationary_end_ = stationary_steering_end_;
  progress_index_ = std::max(progress_index_, completed_stationary_end_);
}

bool OpenSpaceLongitudinalController::computeIdealAccelerationCommand(
  const car::control::InputData &input,
  driver_msgs::DriveCmd *command,
  double *remaining_distance)
{
  MotionReference reference;
  if (!computeMotionReference(input, &reference)) {
    return false;
  }

  // 理想仿真直接使用有符号目标速度和加速度；踏板与扭矩保持为零。
  const double current_velocity = currentSignedVelocity(input);
  const double dt = controlPeriod();
  command->velocity_target = reference.target_velocity;
  command->acc_target = computeAccelerationCommand(
    reference.target_velocity, current_velocity,
    reference.remaining_distance, reference.requests_stop, dt,
    reference.target_acceleration, reference.brake_for_speed_limit);
  // 刹停后的制动指令仍需按 jerk 退回零；这一阶段保持零速，不能积分成反向运动。
  if (std::fabs(current_velocity) <= std::fabs(command->acc_target) * dt &&
      command->acc_target * reference.target_velocity < 0.0) {
    command->velocity_target = 0.0;
  }
  command->throttle_pedal = 0.0;
  command->brake_pedal = 0.0;
  command->engine_torque_target = 0.0;
  *remaining_distance = reference.remaining_distance;
  return true;
}

bool OpenSpaceLongitudinalController::computeCarlaPedalCommand(
  const car::control::InputData &input,
  driver_msgs::DriveCmd *command,
  double *remaining_distance)
{
  MotionReference reference;
  if (!computeMotionReference(input, &reference)) {
    return false;
  }

  const double current_velocity = currentSignedVelocity(input);
  const double dt = controlPeriod();
  const double acceleration_command = computeAccelerationCommand(
    reference.target_velocity, current_velocity,
    reference.remaining_distance, reference.requests_stop, dt,
    reference.target_acceleration);
  const double direction =
    input.trajectory_data.is_forward_shift ? 1.0 : -1.0;
  // 倒车加速时a_cmd为负，乘档位方向后仍得到正的沿行驶方向加速度；
  // 因此踏板选择不能简单使用a_cmd正负号。
  const double drive_direction_acceleration =
    direction * acceleration_command;
  const bool is_forward = input.trajectory_data.is_forward_shift;
  const double brake_gain = is_forward ?
    carla_forward_brake_deceleration_gain_ :
    carla_reverse_brake_deceleration_gain_;
  const double brake_offset = is_forward ?
    carla_forward_brake_offset_ : carla_reverse_brake_offset_;

  double throttle = 0.0;
  double brake = 0.0;
  // 段首允许 v=0、a>0 的规划起步；只有零速且不请求起步加速才保持制动。
  const bool target_stopped =
    std::fabs(reference.target_velocity) <= 1.0e-3 &&
    direction * reference.target_acceleration <= 0.0;
  const bool vehicle_stopped =
    std::fabs(current_velocity) <= stop_speed_tolerance_;
  if (target_stopped && vehicle_stopped) {
    // 末端停稳后维持行车制动，下一周期控制状态机会转入SEGMENT_END_HOLD。
    brake = carla_stop_brake_pedal_ / 100.0;
  } else if (target_stopped) {
    // 只有真正的末端/段中停车请求才使用最低停车制动力。
    brake = 0.05;
  } else {
    const double speed = std::fabs(current_velocity);
    const double coast = carlaCoastDeceleration(is_forward, speed);
    throttle = throttle2D(is_forward, speed, drive_direction_acceleration);
    // 制动只补足自然滑行以外的减速度，不能把总减速度再次全部映射成刹车。
    const double extra_deceleration = std::max(
      0.0, -drive_direction_acceleration - coast - brake_offset);
    const double stopping_deceleration = is_forward ?
      forward_stop_deceleration_ : reverse_coast_deceleration_;
    const bool distance_protection = reference.requests_stop && speed > 1.0e-3 &&
      speed * speed / (2.0 * stopping_deceleration) >= reference.remaining_distance;
    // 实测弱制动在约0.5m/s可能使车辆提前停住，正常低速跟踪用驱动/滑行
    // 调节。距离保护仍允许制动，不能为了平滑而压制必要的停车请求。
    const double brake_authority = distance_protection ? 1.0 : clampValue(
      (speed - carla_brake_release_speed_) /
      (carla_brake_full_speed_ - carla_brake_release_speed_), 0.0, 1.0);
    brake = clampValue(extra_deceleration / brake_gain, 0.0, 1.0) * brake_authority;
  }

  // 油门低通滤波（2026-08-05）：一阶低通平滑油门输出。倒车大转向时实际
  // 速度 v 被轮胎阻力拖着高频波动，速度环跟随放大到油门。低通滤掉高频分量，
  // 只保留低频趋势。截止频率 throttle_lpf_cutoff_hz_（默认 5Hz）。
  if (throttle_lpf_cutoff_hz_ > 0.0) {
    if (throttle_lpf_valid_) {
      const double tau =
        1.0 / (2.0 * 3.141592653589793 * throttle_lpf_cutoff_hz_);
      const double alpha = dt / (tau + dt);
      throttle = alpha * throttle + (1.0 - alpha) * throttle_lpf_value_;
    } else {
      throttle_lpf_valid_ = true;
    }
    throttle_lpf_value_ = throttle;
  }

  // 制动不经过油门低通；切入制动时清掉滤波残留，保证输出踏板互斥。
  if (brake > 1.0e-6) {
    throttle = 0.0;
    throttle_lpf_value_ = 0.0;
  }

  command->velocity_target = reference.target_velocity;
  command->acc_target = acceleration_command;
  command->throttle_pedal = 100.0 * throttle;
  command->brake_pedal = 100.0 * brake;
  command->engine_torque_target = 0.0;
  *remaining_distance = reference.remaining_distance;
  return true;
}

bool OpenSpaceLongitudinalController::computeVehicleCommand(
  const car::control::InputData &input,
  driver_msgs::DriveCmd *command,
  double *remaining_distance)
{
  MotionReference reference;
  if (!vehicle_controller_ || !computeMotionReference(input, &reference)) {
    return false;
  }
  *remaining_distance = reference.remaining_distance;

  // 倒车公共速度环使用负速度；车型层改用沿行驶方向的正加速、负制动约定。
  const double dt = controlPeriod();
  const double signed_acceleration = computeAccelerationCommand(
    reference.target_velocity, currentSignedVelocity(input),
    reference.remaining_distance, false, dt);
  const double direction = input.trajectory_data.is_forward_shift ? 1.0 : -1.0;
  return vehicle_controller_->Compute(
    std::fabs(reference.target_velocity),
    std::fabs(input.chassis_data.current_velocity),
    input.trajectory_data.is_forward_shift,
    direction * signed_acceleration, dt, command);
}

bool OpenSpaceLongitudinalController::computeMotionReference(
  const car::control::InputData &input,
  MotionReference *reference)
{
  const auto &trajectory = input.trajectory_data;
  const auto &points = trajectory.points;
  if (reference == nullptr || points.size() < 2) {
    return false;
  }

  if (output_mode_ == OutputMode::CARLA_PEDAL) {
    // 优化点自带 a；无效输入不能进入 PI 或踏板映射，由外层执行停车保持。
    for (const auto &point : points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.v) || !std::isfinite(point.a)) return false;
    }
  }
  const std::size_t last_index = points.size() - 1;
  progress_index_ = std::min(progress_index_, last_index - 1);
  const auto &vehicle_position = input.location_data.location.pose.pose.position;
  // 允许向后检查少量线段以吸收定位噪声，但最终进度仍保持单调前进。
  const std::size_t search_begin =
    progress_index_ > 2 ? progress_index_ - 2 : 0;

  // 将车辆位置投影到离车最近的轨迹线段，得到连续的段索引和段内比例。
  std::size_t projection_segment = search_begin;
  double projection_ratio = 0.0;
  double projection_distance = std::numeric_limits<double>::infinity();
  for (std::size_t index = search_begin; index < last_index; ++index) {
    const auto &start = points[index];
    const auto &end = points[index + 1];
    const double segment_x = end.x - start.x;
    const double segment_y = end.y - start.y;
    const double length_squared =
      segment_x * segment_x + segment_y * segment_y;
    if (length_squared <= 1.0e-9) {
      continue;
    }

    const double ratio = clampValue(
      ((vehicle_position.x - start.x) * segment_x +
      (vehicle_position.y - start.y) * segment_y) / length_squared,
      0.0, 1.0);
    const double projection_x = start.x + ratio * segment_x;
    const double projection_y = start.y + ratio * segment_y;
    const double distance = std::hypot(
      vehicle_position.x - projection_x,
      vehicle_position.y - projection_y);
    if (distance < projection_distance) {
      projection_distance = distance;
      projection_segment = index;
      projection_ratio = ratio;
    }
  }

  if (projection_segment >= progress_index_) {
    progress_index_ = projection_segment;
  } else {
    // 禁止匹配进度倒退，避免换挡点附近的定位抖动造成目标速度跳变。
    projection_segment = progress_index_;
    projection_ratio = 0.0;
  }

  // 剩余弧长同时供停车速度规划和控制节点的轨迹段结束判定使用。
  double remaining_distance =
    (1.0 - projection_ratio) *
    pointDistance(points[projection_segment], points[projection_segment + 1]);
  for (std::size_t index = projection_segment + 1;
    index < last_index; ++index)
  {
    remaining_distance += pointDistance(points[index], points[index + 1]);
  }

  std::size_t first_stationary_candidate = completed_stationary_end_ + 1;
  if (output_mode_ == OutputMode::CARLA_PEDAL && completed_stationary_end_ == 0) {
    // 同位置的段首零速节点属于起步，不是必须再次停车的段中调轮事件。
    while (first_stationary_candidate < last_index &&
      std::fabs(points[first_stationary_candidate].v) <= 1.0e-3 &&
      pointDistance(points.front(), points[first_stationary_candidate]) <= 1.0e-6) {
      ++first_stationary_candidate;
    }
  }

  double preview_distance = lookahead_distance_;
  if (output_mode_ == OutputMode::CARLA_PEDAL) {
    // 低速时同步缩短前视，避免在最后半米提前读取终点附近的极低速度。
    preview_distance = std::min(lookahead_distance_,
      std::fabs(currentSignedVelocity(input)) * carla_velocity_preview_time_);
    const auto &start = points[projection_segment];
    const auto &end = points[projection_segment + 1];
    if (std::fabs(currentSignedVelocity(input)) <= stop_speed_tolerance_ &&
      std::fabs(start.v) <= 1.0e-3 && std::fabs(end.v) > 1.0e-3) {
      // 段首或调轮完成后，v=a=0 也可能是合法节点。仅起步时参考一小段
      // 计划时间，避免零速、零预瞄互相锁住；不设置全程最低车速。
      const double interval = end.relative_time - start.relative_time;
      const double time = std::max(carla_velocity_preview_time_, nominal_control_period_);
      if (std::isfinite(interval) && interval > 1.0e-6) {
        preview_distance = std::max(preview_distance,
          std::min(lookahead_distance_, pointDistance(start, end) *
            std::min(1.0, time / interval)));
      }
    }
  }

  // 按空间距离而不是轨迹点个数预瞄，避免轨迹采样疏密改变控制效果。
  std::size_t target_index = projection_segment + 1;
  double accumulated_distance =
    (1.0 - projection_ratio) *
    pointDistance(points[projection_segment], points[projection_segment + 1]);
  while (target_index < last_index &&
    accumulated_distance < preview_distance)
  {
    accumulated_distance +=
      pointDistance(points[target_index], points[target_index + 1]);
    ++target_index;
  }

  const bool requests_stop = std::fabs(points.back().v) <= 1.0e-3;
  std::size_t speed_reference_index = target_index;
  if (requests_stop || output_mode_ == OutputMode::VEHICLE) {
    // 预瞄命中末端零速点时，回退到最后一个非零速度点；实际减速由停车包络决定。
    while (speed_reference_index > progress_index_ &&
      std::fabs(points[speed_reference_index].v) <= 1.0e-3)
    {
      --speed_reference_index;
    }
  }

  const double direction = trajectory.is_forward_shift ? 1.0 : -1.0;
  double target_velocity =
    direction * std::fabs(points[speed_reference_index].v);
  if (output_mode_ == OutputMode::IDEAL_ACCELERATION) {
    // 在精确预瞄位置插值，且保留途中最低速度，避免跨过调轮低速区。
    const double segment_length =
      pointDistance(points[projection_segment], points[projection_segment + 1]);
    const double matched_speed_squared =
      (1.0 - projection_ratio) * points[projection_segment].v * points[projection_segment].v +
      projection_ratio * points[projection_segment + 1].v * points[projection_segment + 1].v;
    const std::size_t preview_begin = target_index - 1;
    const double preview_length = pointDistance(points[preview_begin], points[target_index]);
    const double preview_ratio = preview_length > 1.0e-9 ? clampValue(
      1.0 - (accumulated_distance - lookahead_distance_) / preview_length, 0.0, 1.0) : 1.0;
    double preview_speed = std::sqrt(std::max(0.0,
      (1.0 - preview_ratio) * points[preview_begin].v * points[preview_begin].v +
      preview_ratio * points[target_index].v * points[target_index].v));
    for (std::size_t index = projection_segment + 1; index < target_index; ++index) {
      preview_speed = std::min(preview_speed, std::fabs(points[index].v));
    }
    // 实际仍快于当前位置速度时，先完成减速，不提前追逐后方的加速点。
    const double matched_speed = std::sqrt(std::max(0.0, matched_speed_squared));
    // 末点零速由停车距离保护执行；不能因预瞄提前命中末点，就在预瞄距离外停下。
    if (requests_stop && target_index == last_index) {
      preview_speed = std::max(preview_speed, matched_speed);
    }
    if (std::fabs(currentSignedVelocity(input)) > matched_speed + stop_speed_tolerance_) {
      preview_speed = std::min(preview_speed, matched_speed);
    }
    target_velocity = direction * preview_speed;
    reference->target_acceleration = segment_length > 1.0e-9 ? direction *
      (points[projection_segment + 1].v * points[projection_segment + 1].v -
       points[projection_segment].v * points[projection_segment].v) / (2.0 * segment_length) : 0.0;
    if (std::fabs(currentSignedVelocity(input)) > matched_speed + stop_speed_tolerance_) {
      reference->target_acceleration = direction * std::min(
        direction * reference->target_acceleration, 0.0);
    }
    // 对前方低速点也预估 jerk 受限减速距离，不能只在整段终点提前制动。
    const double speed = std::fabs(currentSignedVelocity(input));
    double distance = (1.0 - projection_ratio) * segment_length;
    for (std::size_t index = projection_segment + 1; index <= last_index; ++index) {
      const double limit = std::fabs(points[index].v);
      const double braking_distance = jerkLimitedStoppingDistance(
        speed, direction * previous_acceleration_command_, max_deceleration_, max_jerk_, limit);
      if (limit < speed && braking_distance + speed * nominal_control_period_ >= distance) {
        reference->brake_for_speed_limit = true;
        break;
      }
      if (index < last_index) distance += pointDistance(points[index], points[index + 1]);
    }

  }
  if (output_mode_ == OutputMode::CARLA_PEDAL) {
    const std::size_t preview_begin = target_index - 1;
    const double length = pointDistance(points[preview_begin], points[target_index]);
    double ratio = length > 1.0e-9 ? clampValue(
      1.0 - (accumulated_distance - preview_distance) / length, 0.0, 1.0) : 1.0;
    std::size_t reference_begin = preview_begin;
    std::size_t reference_end = target_index;

    // 预瞄不得越过尚未执行的段中零速事件。命中停车点但尚未接近时，
    // 使用当前位置参考，避免提前取零速后停在停车点之外。
    bool preview_reaches_stop = requests_stop && target_index == last_index;
    bool near_stationary_stop = false;
    for (std::size_t index = first_stationary_candidate;
      index <= target_index && index < last_index; ++index) {
      if (std::fabs(points[index].v) <= 1.0e-3) {
        preview_reaches_stop = true;
        double distance_to_stop = 0.0;
        if (index > projection_segment) {
          distance_to_stop = (1.0 - projection_ratio) *
            pointDistance(points[projection_segment], points[projection_segment + 1]);
          for (std::size_t i = projection_segment + 1; i < index; ++i) {
            distance_to_stop += pointDistance(points[i], points[i + 1]);
          }
        }
        near_stationary_stop = distance_to_stop <= 0.05;
        break;
      }
    }
    const double matched_speed = std::sqrt(std::max(0.0,
      (1.0 - projection_ratio) * points[projection_segment].v * points[projection_segment].v +
      projection_ratio * points[projection_segment + 1].v * points[projection_segment + 1].v));
    const double preview_speed = std::sqrt(std::max(0.0,
      (1.0 - ratio) * points[preview_begin].v * points[preview_begin].v +
      ratio * points[target_index].v * points[target_index].v));
    if (preview_reaches_stop ||
      (std::fabs(currentSignedVelocity(input)) > matched_speed + stop_speed_tolerance_ &&
      preview_speed > matched_speed)) {
      reference_begin = projection_segment;
      reference_end = projection_segment + 1;
      ratio = projection_ratio;
    }
    const auto &start = points[reference_begin];
    const auto &end = points[reference_end];
    target_velocity = direction * std::sqrt(std::max(0.0,
      (1.0 - ratio) * start.v * start.v + ratio * end.v * end.v));
    // a 使用优化轨迹自带的有符号节点值，与速度在同一位置插值。
    // 倒车的加速本来就是负 a，不得在这里再次乘方向；踏板层统一转换。
    reference->target_acceleration = (1.0 - ratio) * start.a + ratio * end.a;
    if (near_stationary_stop) {
      target_velocity = 0.0;
      reference->target_acceleration = 0.0;
    }
    if (std::fabs(currentSignedVelocity(input)) > matched_speed + stop_speed_tolerance_) {
      reference->target_acceleration = direction * std::min(
        direction * reference->target_acceleration, 0.0);
    }
  }
  if (output_mode_ == OutputMode::IDEAL_ACCELERATION ||
    output_mode_ == OutputMode::CARLA_PEDAL) {
    const double speed = std::fabs(currentSignedVelocity(input));
    const double segment_length =
      pointDistance(points[projection_segment], points[projection_segment + 1]);
    // 优化器可能在段中停车调轮：先停稳，再等待实际转角到位，不能只靠空间预瞄跳过。
    if (!stationary_steering_active_ && speed <= stop_speed_tolerance_) {
      for (std::size_t index = first_stationary_candidate; index < last_index; ++index) {
        if (std::fabs(points[index].v) > 1.0e-3) continue;
        std::size_t end = index;
        while (end + 1 < last_index && std::fabs(points[end + 1].v) <= 1.0e-3 &&
          pointDistance(points[index], points[end + 1]) <= 0.05) ++end;
        double distance_to_stop = 0.0;
        if (index > projection_segment) {
          distance_to_stop = (1.0 - projection_ratio) * segment_length;
          for (std::size_t i = projection_segment + 1; i < index; ++i) {
            distance_to_stop += pointDistance(points[i], points[i + 1]);
          }
        }
        if (projection_segment <= end + 1 &&
          distance_to_stop <= (output_mode_ == OutputMode::CARLA_PEDAL ?
            0.05 : lookahead_distance_ + 0.05)) {
          stationary_steering_active_ = true;
          stationary_steering_end_ = end;
          stationary_steering_curvature_ = direction * points[end].kappa;
          ROS_INFO_STREAM("[open_space_lon] stationary steering at points " << index << ".." << end);
        }
        break;
      }
    }
    if (stationary_steering_active_) {
      target_velocity = 0.0;
      reference->target_acceleration = 0.0;
    }
  }
  if (requests_stop || output_mode_ == OutputMode::VEHICLE) {
    // 随剩余距离收紧目标速度，并在末端小范围内明确下发零速。
    // 先保留原停车能力上界；CARLA再按低速可控减速度收紧舒适停车参考。
    // 该参考不替代computeAccelerationCommand中的停车距离保护。
    const double stop_deceleration = output_mode_ == OutputMode::VEHICLE ?
      max_deceleration_ :
      (trajectory.is_forward_shift ? forward_stop_deceleration_ :
                                     max_deceleration_);
    double braking_limit = std::sqrt(
      std::max(0.0, 2.0 * stop_deceleration * remaining_distance));
    if (output_mode_ == OutputMode::CARLA_PEDAL && requests_stop &&
      carla_brake_release_speed_ > 0.0) {
      // 低速弱制动不可线性控制时，需要更长的柔和减速距离。仅限制末端参考，
      // 远离末端仍使用LIOM的v/a；包络生效时同步调整a，保持速度与前馈一致。
      const double gentle_deceleration = trajectory.is_forward_shift ?
        carla_forward_terminal_deceleration_ : carla_reverse_terminal_deceleration_;
      const double gentle_distance = carla_brake_release_speed_ * carla_brake_release_speed_ /
        (2.0 * gentle_deceleration);
      const double approach_deceleration = std::min(max_deceleration_, max_acceleration_);
      const double feasible_limit = std::sqrt(2.0 * gentle_deceleration *
        std::min(remaining_distance, gentle_distance) + 2.0 * approach_deceleration *
        std::max(0.0, remaining_distance - gentle_distance));
      braking_limit = std::min(braking_limit, feasible_limit);
      if (feasible_limit < std::fabs(target_velocity)) {
        reference->target_acceleration = -direction *
          (remaining_distance <= gentle_distance ? gentle_deceleration : approach_deceleration);
      }
    }
    if (output_mode_ == OutputMode::CARLA_PEDAL &&
      braking_limit < std::fabs(target_velocity)) {
      // 停车包络覆盖了速度参考时，不能继续叠加规划中的正向加速。
      reference->target_acceleration = direction * std::min(
        direction * reference->target_acceleration, 0.0);
    }
    target_velocity = std::copysign(
      std::min(std::fabs(target_velocity), braking_limit), direction);
    if (remaining_distance <= 0.05) {
      target_velocity = 0.0;
      if (output_mode_ == OutputMode::CARLA_PEDAL) reference->target_acceleration = 0.0;
    }
  }

  reference->target_velocity = target_velocity;
  reference->remaining_distance = remaining_distance;
  reference->requests_stop = requests_stop;
  return true;
}

double OpenSpaceLongitudinalController::computeAccelerationCommand(
  double target_velocity,
  double current_velocity,
  double remaining_distance,
  bool requests_stop,
  double dt,
  double feedforward_acceleration,
  bool brake_for_speed_limit)
{
  const bool reverse = target_velocity < -1.0e-3 ||
    (std::fabs(target_velocity) <= 1.0e-3 && current_velocity < 0.0);
  const double kp = reverse ? reverse_speed_kp_ : forward_speed_kp_;
  const double ki = reverse ? reverse_speed_ki_ : forward_speed_ki_;
  const double speed_error = target_velocity - current_velocity;
  const bool braking =
    std::fabs(target_velocity) < std::fabs(current_velocity) ||
    current_velocity * target_velocity < 0.0;
  const double acceleration_limit =
    braking ? max_deceleration_ : max_acceleration_;

  // 先预测本周期积分结果；输出已饱和且误差继续推向饱和方向时停止积分。
  const double candidate_integral = clampValue(
    speed_error_integral_ + speed_error * dt,
    -speed_integral_limit_, speed_integral_limit_);
  const double candidate_command =
    feedforward_acceleration + kp * speed_error + ki * candidate_integral;
  const bool saturated_high = candidate_command > acceleration_limit;
  const bool saturated_low = candidate_command < -acceleration_limit;
  if ((!saturated_high && !saturated_low) ||
    (saturated_high && speed_error < 0.0) ||
    (saturated_low && speed_error > 0.0))
  {
    speed_error_integral_ = candidate_integral;
  }

  double acceleration_command = clampValue(
    feedforward_acceleration + kp * speed_error + ki * speed_error_integral_,
    -acceleration_limit, acceleration_limit);

  if (output_mode_ == OutputMode::IDEAL_ACCELERATION && max_jerk_ > 0.0 && !braking) {
    // 加速度降到零仍会继续提速：靠近目标速度时按 jerk 提前收油，而不是到达后才收。
    const double direction = target_velocity >= 0.0 ? 1.0 : -1.0;
    const double release_limit = std::sqrt(2.0 * max_jerk_ *
      std::max(0.0, std::fabs(target_velocity) - std::fabs(current_velocity)));
    acceleration_command = direction * std::min(direction * acceleration_command, release_limit);
  }

  if (brake_for_speed_limit) {
    acceleration_command = -std::copysign(max_deceleration_, current_velocity);
  }

  if (requests_stop && std::fabs(current_velocity) > 1.0e-3) {
    // 比较实际所需停车距离与剩余弧长，必要时优先制动并清除速度积分。
    // 理想仿真考虑当前加速度和 jerk；踏板后端保留原实测停车减速度估算。
    const double direction = current_velocity >= 0.0 ? 1.0 : -1.0;
    const double required_stopping_distance = output_mode_ == OutputMode::IDEAL_ACCELERATION ?
      jerkLimitedStoppingDistance(std::fabs(current_velocity),
        direction * previous_acceleration_command_, max_deceleration_, max_jerk_) +
        std::fabs(current_velocity) * dt :
      current_velocity * current_velocity /
          (2.0 * (reverse ? reverse_coast_deceleration_ :
                            forward_stop_deceleration_));
    if (required_stopping_distance >= remaining_distance) {
      acceleration_command =
        -std::copysign(max_deceleration_, current_velocity);
      speed_error_integral_ = 0.0;
    }
  }

  if (max_jerk_ > 0.0) {
    // 限制相邻控制周期的加速度变化，模拟制动力建立过程并减小纵向冲击。
    const double max_delta = max_jerk_ * dt;
    acceleration_command = clampValue(
      acceleration_command,
      previous_acceleration_command_ - max_delta,
      previous_acceleration_command_ + max_delta);
  }
  previous_acceleration_command_ = acceleration_command;
  return acceleration_command;
}

double OpenSpaceLongitudinalController::currentSignedVelocity(
  const car::control::InputData &input) const
{
  // 部分底盘只反馈速度绝对值，泊车段方向用于恢复控制计算所需的速度符号。
  const double direction =
    input.trajectory_data.is_forward_shift ? 1.0 : -1.0;
  return direction * std::fabs(input.chassis_data.current_velocity);
}

double OpenSpaceLongitudinalController::throttle2D(
  const bool is_forward, const double speed, const double drive_accel) const
{
  const std::vector<double> &speed_table =
    is_forward ? forward_throttle_speed_table_ : reverse_throttle_speed_table_;
  const std::vector<double> &hold_table =
    is_forward ? forward_throttle_hold_table_ : reverse_throttle_hold_table_;
  const double gain = is_forward ? forward_throttle_gain_ : reverse_throttle_gain_;

  // 标定表缺失或损坏时回退到旧的仿射模型 (a = G*T - offset)。
  if (speed_table.size() < 2 || speed_table.size() != hold_table.size()) {
    const double offset =
      is_forward ? carla_forward_throttle_offset_ : carla_reverse_throttle_offset_;
    const double g = is_forward ?
      carla_forward_throttle_acceleration_gain_ :
      carla_reverse_throttle_acceleration_gain_;
    return clampValue((drive_accel + offset) / std::max(1.0e-3, g), 0.0, 1.0);
  }

  return clampValue(tableValue(speed_table, hold_table, speed) +
    drive_accel / std::max(0.1, gain), 0.0, 1.0);
}

double OpenSpaceLongitudinalController::carlaCoastDeceleration(
  const bool is_forward, const double speed) const
{
  const auto &grid = is_forward ? forward_throttle_speed_table_ : reverse_throttle_speed_table_;
  const auto &coast = is_forward ? forward_coast_deceleration_table_ : reverse_coast_deceleration_table_;
  if (!coast.empty()) return tableValue(grid, coast, speed);
  // 未提供实测滑行表时，由现有油门保持模型估计；不外推损坏的标定表。
  const double gain = is_forward ? forward_throttle_gain_ : reverse_throttle_gain_;
  return std::max(0.01, gain * throttle2D(is_forward, speed, 0.0));
}

double OpenSpaceLongitudinalController::controlPeriod()
{
  const ros::Time now = ros::Time::now();
  double dt = nominal_control_period_;
  if (!previous_compute_time_.isZero()) {
    const double measured_dt = (now - previous_compute_time_).toSec();
    // 回调间隔异常时退回标称周期，防止一次时间跳变放大积分量和jerk步长。
    if (measured_dt > 1.0e-3 && measured_dt < 0.2) {
      dt = measured_dt;
    }
  }
  previous_compute_time_ = now;
  return dt;
}

OpenSpaceLongitudinalController::OutputMode
OpenSpaceLongitudinalController::parseOutputMode(const std::string &mode)
{
  if (mode == "ideal_acceleration") {
    return OutputMode::IDEAL_ACCELERATION;
  }
  if (mode == "carla_pedal") {
    return OutputMode::CARLA_PEDAL;
  }
  if (mode == "vehicle") {
    return OutputMode::VEHICLE;
  }
  ROS_WARN_STREAM("[open_space_lon] output mode '" << mode
    << "' is disabled; no longitudinal command will be generated");
  return OutputMode::DISABLED;
}

const char *OpenSpaceLongitudinalController::outputModeName(OutputMode mode)
{
  switch (mode) {
    case OutputMode::IDEAL_ACCELERATION:
      return "ideal_acceleration";
    case OutputMode::CARLA_PEDAL:
      return "carla_pedal";
    case OutputMode::VEHICLE:
      return "vehicle";
    case OutputMode::DISABLED:
      return "disabled";
  }
  return "unknown";
}

}  // namespace trajectory_follower
}  // namespace control
}  // namespace motion
}  // namespace autoware
