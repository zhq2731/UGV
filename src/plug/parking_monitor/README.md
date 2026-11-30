# 泊车过程监控

独立 Qt 桌面窗口，只订阅数据，不发布车辆控制、目标点或运动开始指令。
显示规划/实际后轴轨迹，以及规划值、控制目标、车辆实际反馈的速度、加速度和等效前轮转角。

## 启动

```bash
source devel/setup.bash
roslaunch parking_monitor parking-monitor.launch
```

界面默认按泊车任务自动记录，也提供“开始新记录 / 停止并保存”。
新任务由 `/open_space_task_reset` 识别；在任务中途打开窗口时，首条轨迹也可触发记录。
收到 `/open_space_goal_reached` 后继续保留 2 秒停车/回轮数据，再自动保存。
同一任务的换挡、换段不拆成多个记录。手动停止后，同一任务不会自行重新开始录制。

默认目录是工程 `logs/parking_monitor/<日期时间>/`，可在窗口选择其他目录：

- `samples.csv`：时间对齐的曲线数据，包含规划、控制、反馈、踏板与信号时间差。
- `trajectories.csv`：接收到的原始轨迹点。
- `raw.bag`：原始订阅话题，用于离线复核。未正常完成写入时保留 `.bag.active`。
- `metadata.json`：参数、数据来源、结束原因、写入错误和样本数。

“打开记录”支持本工具和原有诊断 bag；可按任务筛选、拖动时间位置、播放查看。
“导出 CSV”导出所选任务完整样本，并附带原始轨迹 CSV 和数据来源 JSON；时间窗口只影响显示。
“刷新曲线”可以暂停绘图以便缩放，后台录制继续；“保存曲线图”导出 PNG。

## 数据含义

| 曲线 | 数据来源 |
|---|---|
| 规划速度/加速度 | `/trajectory` 在当前车辆投影位置插值，不加控制预瞄、不覆盖原始点 a |
| 控制目标速度/加速度 | `/auto_chassis_drive_cmd`，包含控制器末端约束、反馈和限幅 |
| 实际速度 | `/chassis.current_velocity`，按实际档位恢复前进正、倒车负 |
| 实际加速度（默认） | 实际有符号速度在 0.2 秒窗口内做直线回归；估计值按窗口中心时间绘制 |
| 规划前轮角 | `atan(轴距 × 行驶方向 × kappa)`，转换为度 |
| 控制前轮角 | `/control/open_space_mpc/desired_tire_angle`；不可用时由方向盘指令与配置比例恢复 |
| 实际前轮角 | `/chassis.front_wheel_angle`，单位度，为工程使用的等效前轮角 |

当前 CARLA 桥接没有填写 `current_acceleration`，默认零值不作为实际加速度。
只有确认底盘已正确发布该字段时，才使用 `acceleration_source:=chassis`。
差分估计基于 ROS 消息时间，不是 CARLA 原生加速度传感器；仿真时间与 ROS 时间速率不一致时，
应先统一时间基准，再进行物理量的精确比较。界面不人为平移控制信号来消除车辆响应延迟。

超时的定位/控制信号显示为缺失值。换挡和消息时间回退/长间隔会重置加速度估计，避免制造假尖峰。
历史显示最多保留 90000 个样本；正在写入的 CSV / bag 不受此显示上限裁剪。

## 离线查看

```bash
rosrun parking_monitor parking_dashboard.py --bag /绝对路径/parking.bag
```

离线方式不需要运行 ROS Master，也不会向现有 ROS 网络发布记录里的消息。
依赖 ROS Noetic、PyQt5、Matplotlib、NumPy；不额外依赖 pyqtgraph 或浏览器服务。
