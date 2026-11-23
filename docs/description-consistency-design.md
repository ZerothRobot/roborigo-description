# RoboRigo 描述一致性与跨仓库校验设计

## 目标

统一 RoboRigo 的执行器速度、机器人根部高度、IMU 安装定义，并通过 `roborigo-pipeline` 提供跨仓库一致性检查接口。

## 参数来源

- `config/joints.yaml`：关节顺序、轴、位置限位、URDF/MJCF 根部站立高度和训练初始状态。
- `config/actuators.yaml`：执行器组、10 Nm/25 Nm 模组规格、关节侧速度限制、组合力矩上限。
- `config/imu.yaml`：IMU 父连杆、安装位置和姿态、传感器名称。
- `assets/roborigo/urdf/roborigo.urdf`：几何、质心、惯量和关节物理描述。

## 执行器规则

实际装机映射为：`left/right_thigh_pitch_joint`、`left/right_thigh_roll_joint`、
`left/right_knee_joint` 共 6 个关节使用 25 Nm 峰值模组；其余 15 个关节使用
10 Nm 峰值模组。`effort_limit` 表示单模组的手册峰值扭矩，用于 URDF 与硬件接口；
`effort_limit_sim` 表示仿真力矩上限，当前与 `effort_limit` 一致，用于 MJCF 和仿真执行器配置。
旧 50/20/40 Nm 仿真探针值已移除；训练与 USD 使用同一套 25/10 Nm 力矩上限。

`action_scale` 保持既有部署契约，不随力矩上限收紧而重算；收紧后受影响策略需要重训。

`velocity_limit` 取自权威 URDF：25 Nm 关节与非踝部 10 Nm 关节为 `24 rad/s`，
踝 pitch/roll 为 `12 rad/s`。手册额定负载转速为 120 rpm（换算 `12.5663706144 rad/s`），
两者存在差异，本轮按 URDF 统一，硬件侧仍需确认。

## 高度语义

- `root_stand_height = 0.368`：MJCF 根 body 的站立高度，对应零关节角下足端接触地面。
- `initial_state.base_position = 0.3617`：当前训练/上电初始关节姿态下的基座高度。
- 消费方不得继续硬编码 `0.40`，应从描述包读取训练初始高度。

## IMU 语义

IMU 位置按用户约定取 URDF `base_link` 的惯性原点：

`[0.007609534077331656, -7.380366602430244e-06, 0.03451206467381301]`

姿态取 `wxyz = [1, 0, 0, 0]`。该值表示 IMU 坐标系与 `base_link` 对齐；位置取模型质心原点的工程约定，不代表真实传感器安装位置的实测值。

MJCF 保留角速度、线速度和加速度传感器，并增加 `framequat`，用于提供与基座姿态一致的仿真姿态观测。

## 一致性检查

`roborigo-pipeline` 的 description 检查接口负责检查：

- joints.yaml 与 URDF、MJCF 的关节顺序、轴、位置限位和速度限制；
- actuator groups 对全部关节的唯一覆盖、力矩和速度字段；
- 电机型号、峰值扭矩与额定负载速度换算；
- URDF 硬件 effort/velocity 与 MJCF 仿真能力探针范围；
- MJCF 执行器力矩范围、关节阻尼、摩擦和电枢惯量；
- IMU site 位姿、`framequat`、角速度/线速度/加速度传感器；
- 根部站立高度和训练初始高度；
- `roborigo-retarget`、`roborigo-rl-mjlab`、`roborigo-rl-isaaclab` 和 `roborigo-web` 的资产副本、manifest 与消费者配置。

检查结果继续通过现有 `scripts/check_description.py` 输出文本或 JSON，供 CI 和其他工具调用。
