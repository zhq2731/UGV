#ifndef TRAJECTORY_FOLLOWER__OPEN_SPACE_LONGITUDINAL_CONTROLLER_HPP_
#define TRAJECTORY_FOLLOWER__OPEN_SPACE_LONGITUDINAL_CONTROLLER_HPP_

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <ros/ros.h>

#include "control/controller/lon_controller.h"
#include "driver_msgs/DriveCmd.h"
#include "trajectory_follower/zhito_parking_longitudinal_controller.hpp"

namespace autoware
{
namespace motion
{
namespace control
{
namespace trajectory_follower
{

/**
 * @brief 开放空间泊车专用纵向控制器
 *
 * 控制器读取与参考线纵控相同的输入，内部选择理想加速度仿真、CARLA踏板
 * 或实车执行后端。泊车流程状态机仍由控制节点负责，本类只在轨迹执行阶段
 * 计算纵向命令。
 */
class OpenSpaceLongitudinalController
{
public:
  explicit OpenSpaceLongitudinalController(const ros::NodeHandle &node);

  /**
   * @brief 计算当前周期的泊车纵向命令
   * @param input 轨迹、定位、底盘和运动开始命令
   * @param command 输出的速度、加速度或踏板命令
   * @param remaining_distance 当前投影位置到轨迹末端的剩余弧长
   * @return 当前执行后端已实现且命令有效时返回true
   */
  bool Compute(
    const car::control::InputData &input,
    driver_msgs::DriveCmd *command,
    double *remaining_distance);

  /** @brief 新轨迹段、换挡或任务重置时清除纵控内部历史。 */
  void Reset();

  /** @brief 段中零速调轮时提供带档位符号的曲率及调轮段末点。 */
  bool GetStationarySteeringReference(double *curvature, std::size_t *end_index) const;
  /** @brief 实际前轮角到位后消费本次零速要求，允许沿后续轨迹重新起步。 */
  void CompleteStationarySteering();

  /** @brief 仅实车模式启用底盘运动开始和驻车制动联锁。 */
  bool IsVehicleMode() const { return output_mode_ == OutputMode::VEHICLE; }

private:
  // 输出后端由控制器内部选择，控制节点无需区分仿真、CARLA和实车。
  enum class OutputMode
  {
    IDEAL_ACCELERATION,  // 输出目标速度和目标加速度，供当前轻量仿真节点积分。
    CARLA_PEDAL,         // 将期望加速度映射为CARLA/Lite使用的油门、制动百分比。
    VEHICLE,             // 输出智拓底盘油门与 XBR 命令。
    DISABLED,            // 未配置或配置错误时不输出纵向命令。
  };

  /**
   * @brief 从轨迹几何和当前车辆位置提取出的单周期纵向参考
   *
   * target_velocity已经带有前进为正、倒车为负的符号；remaining_distance
   * 是车辆在当前轨迹段上的投影点到末点的弧长，而不是车辆到末点的直线距离。
   */
  struct MotionReference
  {
    double target_velocity{0.0};
    double target_acceleration{0.0};
    bool brake_for_speed_limit{false};
    double remaining_distance{0.0};
    bool requests_stop{true};
  };

  /** @brief 当前轻量仿真后端：输出目标速度及经过PI、加速度、jerk限制的加速度。 */
  bool computeIdealAccelerationCommand(
    const car::control::InputData &input,
    driver_msgs::DriveCmd *command,
    double *remaining_distance);
  /**
   * @brief CARLA踏板控制后端
   *
   * 先复用统一的轨迹投影与速度闭环得到有符号期望加速度，再依据当前档位
   * 转成沿行驶方向的加减速度，最后通过可配置执行器增益反算油门和制动。
   */
  bool computeCarlaPedalCommand(
    const car::control::InputData &input,
    driver_msgs::DriveCmd *command,
    double *remaining_distance);
  /** @brief 使用公共速度环及智拓底盘执行器映射输出实车命令。 */
  bool computeVehicleCommand(
    const car::control::InputData &input,
    driver_msgs::DriveCmd *command,
    double *remaining_distance);
  /**
   * @brief 将车辆位置投影到当前轨迹段，并按弧长生成预瞄速度与停车参考
   *
   * 处理流程为：最近线段投影 -> 单调进度更新 -> 剩余弧长累计 ->
   * 空间预瞄 -> 前倒车符号恢复 -> 末端停车速度包络。
   */
  bool computeMotionReference(
    const car::control::InputData &input,
    MotionReference *reference);
  /**
   * @brief 根据速度误差计算加速度命令
   *
   * 前进和倒车分别选择参数，随后依次执行PI、抗积分饱和、加减速度限幅、
   * jerk受限停车保护以及相邻周期jerk限幅。
   */
  double computeAccelerationCommand(
    double target_velocity,
    double current_velocity,
    double remaining_distance,
    bool requests_stop,
    double dt,
    double feedforward_acceleration = 0.0,
    bool brake_for_speed_limit = false);
  /** @brief 根据当前轨迹方向把底盘速度绝对值恢复成控制器使用的有符号速度。 */
  double currentSignedVelocity(const car::control::InputData &input) const;
  /**
   * @brief 2D 油门查表：T(v,a) = T_hold(v) + a/G
   *
   * T_hold(v) 由速度保持标定插值得到，随速度变化；G 为常数增益。
   * 用于消除一维仿射模型在高/低速巡航时的油门猎振。表缺失时回退仿射模型。
   */
  double throttle2D(
    bool is_forward, double speed, double drive_accel) const;
  /** @brief 当前速度下零油门、零制动的实测沿行驶方向减速度。 */
  double carlaCoastDeceleration(bool is_forward, double speed) const;
  /** @brief 获取本周期实际时间间隔；异常间隔回退到配置的标称控制周期。 */
  double controlPeriod();
  /** @brief 解析纵控后端名称；未知名称保持禁用。 */
  static OutputMode parseOutputMode(const std::string &mode);
  static const char *outputModeName(OutputMode mode);

  OutputMode output_mode_{OutputMode::DISABLED};
  std::unique_ptr<ZhitoParkingLongitudinalController> vehicle_controller_;
  double vehicle_standstill_deceleration_{0.9};
  // 轨迹参考生成参数。
  double lookahead_distance_{0.5};
  // CARLA 按实际车速乘预瞄时间生成距离，lookahead_distance_ 仅作为上限。
  double carla_velocity_preview_time_{0.1};
  // 前进、倒车独立速度闭环参数，便于后续针对不同传动特性分别标定。
  double forward_speed_kp_{1.5};
  double forward_speed_ki_{0.0};
  double reverse_speed_kp_{1.5};
  double reverse_speed_ki_{0.0};
  double speed_integral_limit_{0.5};
  // 纵向舒适性和执行器能力约束。
  double max_acceleration_{0.5};
  double max_deceleration_{1.0};
  double max_jerk_{2.0};
  double nominal_control_period_{0.02};
  // CARLA/Lite归一化踏板执行器模型。Cybertruck前进和倒车的传动、
  // 发动机制动差异很大，因此两方向独立标定。DriveCmd仍使用0～100百分比。
  double carla_forward_throttle_acceleration_gain_{3.0};
  double carla_reverse_throttle_acceleration_gain_{3.0};
  double carla_forward_throttle_offset_{0.15};
  double carla_reverse_throttle_offset_{0.15};
  double carla_forward_brake_deceleration_gain_{6.0};
  double carla_reverse_brake_deceleration_gain_{6.0};
  double carla_forward_brake_offset_{0.15};
  double carla_reverse_brake_offset_{0.15};
  // 正常低速跟踪退出弱制动，最终停车和距离保护仍允许直接制动。
  double carla_brake_release_speed_{0.0};
  double carla_brake_full_speed_{0.0};
  double carla_forward_terminal_deceleration_{1.0};
  double carla_reverse_terminal_deceleration_{1.0};
  // 油门低通滤波截止频率 (Hz)：平滑油门输出，抑制倒车大转向时实际速度 v
  // 的物理波动经速度环放大导致的油门高频波动。0 表示禁用。
  double throttle_lpf_cutoff_hz_{5.0};
  double carla_stop_brake_pedal_{20.0};
  double stop_speed_tolerance_{0.05};
  // 倒车自然滑行减速度（2026-08-04 重新标定实测 1.4~2.0 m/s²，取 1.8）。
  // 倒车停车距离估算用该值而非 max_deceleration，避免滑行提前触发导致停在换挡点前。
  double reverse_coast_deceleration_{1.8};
  // 前进实际停车减速度（刹车标定 B=0.08 时 D≈1.1~1.2，取 1.1）。
  // 用于前进停车距离估算与制动包络，避免"刹停过早→停不到终点→再启动"。
  double forward_stop_deceleration_{1.1};
  // 速度保持标定与动态增益：T_hold(v) + a/G。
  std::vector<double> forward_throttle_speed_table_;
  std::vector<double> forward_throttle_hold_table_;
  std::vector<double> reverse_throttle_speed_table_;
  std::vector<double> reverse_throttle_hold_table_;
  // 与对应方向油门速度表共享速度坐标，取值为正的滑行减速度。
  std::vector<double> forward_coast_deceleration_table_;
  std::vector<double> reverse_coast_deceleration_table_;
  double forward_throttle_gain_{8.0};
  double reverse_throttle_gain_{5.75};

  // 以下状态只属于当前已激活轨迹段，切换轨迹段时由Reset统一清除。
  std::size_t progress_index_{0};
  bool stationary_steering_active_{false};
  std::size_t stationary_steering_end_{0};
  std::size_t completed_stationary_end_{0};
  double stationary_steering_curvature_{0.0};
  double speed_error_integral_{0.0};
  double previous_acceleration_command_{0.0};
  ros::Time previous_compute_time_;
  // 油门低通滤波状态：上一帧滤波值和是否有效（段首/Reset 后无效）。
  double throttle_lpf_value_{0.0};
  bool throttle_lpf_valid_{false};
};

}  // namespace trajectory_follower
}  // namespace control
}  // namespace motion
}  // namespace autoware

#endif  // TRAJECTORY_FOLLOWER__OPEN_SPACE_LONGITUDINAL_CONTROLLER_HPP_
