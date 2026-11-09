# origo-description

**Origo 机器人描述的权威来源。**

本仓库定义 Origo 人形机器人的几何、运动学与执行器参数。
`origo-retarget`、`origo-rl-mjlab`、`origo-rl-isaaclab`、`origo-deploy`
均从本仓库消费机器人描述。

---

## 为什么必须有这个仓库

本仓库为所有消费方提供三处一致的基准：

- 关节**顺序**一致 → 策略输出的动作映射到正确的关节
- 关节**限位**一致 → 训练时合法的姿态在实机上同样合法
- 执行器**增益**一致 → 策略从仿真到实机的表现保持一致

描述一旦出现分歧，问题会以"仿真能跑、实机表现偏离"的形式静默出现，
成为 sim2real 中排查成本最高的一类 bug。

**因此：出现偏差时以本仓库的取值为准。**

---

## 机器人规格

| 项 | 值 |
|---|---|
| 自由度 | **21**（12 腿 + 1 躯干 + 8 臂） |
| 关节类型 | 全部为铰链关节（hinge），另有 1 个浮动基座 |
| 执行器 | 4 个 25 Nm 峰值模组、17 个 10 Nm 峰值模组，按 4 组参数配置 |
| 关节命名 | `<side>_<link>_<joint>`，如 `left_thigh_pitch_joint` |
| 资产格式 | URDF（源）/ MJCF（MuJoCo）/ USD（Isaac） |

### 电机映射与限制

| 模组 | 装机关节 | 峰值扭矩 |
|---|---|---:|
| 25 Nm | `left_thigh_pitch_joint`、`left_knee_joint`、`right_thigh_pitch_joint`、`right_knee_joint` | 25 Nm |
| 10 Nm | 其余 17 个关节 | 10 Nm |

`effort_limit` 表示单个关节模组的手册峰值扭矩，写入 URDF 并供硬件接口读取。
`effort_limit_sim` 为仿真力矩上限，当前与 `effort_limit` 一致（4 个 25 Nm、17 个 10 Nm），
避免训练使用高于实机的力矩；旧 50/20/40 Nm 仿真探针值已移除。
手册额定负载转速为 120 rpm，`velocity_limit` 统一按该值换算为 `12.5663706144 rad/s`。
`action_scale` 保持既有部署契约；收紧力矩上限后，受影响策略需要重训。

### V2 变体

`origo_v2` 与 V1 的关节拓扑、连杆几何、IMU 安装一致，仅更换执行器模组：

| 执行器组 | 关节数 | V1 模组 | V2 模组 | V2 峰值扭矩 |
|---|---|---:|---:|---:|
| `leg`（`thigh_pitch` / `knee`） | 4 | 25 Nm | 55 Nm | 55 Nm |
| 其余关节 | 17 | 10 Nm | 25 Nm | 25 Nm |

V2 的 55 Nm 关节暂用 25 Nm 的惯量与摩擦辨识值，需在实机系统辨识后更新。
选择方式见「使用方式 · 选择机器人变体」。

### 自由度分布

| 部位 | 数量 | 关节 |
|---|---|---|
| 左腿 | 6 | `left_thigh_{pitch,roll,yaw}_joint`、`left_knee_joint`、`left_ankle_{pitch,roll}_joint` |
| 右腿 | 6 | 同上（right） |
| 躯干 | 1 | `torso_joint` |
| 左臂 | 4 | `left_arm_{pitch,roll,yaw}_joint`、`left_elbow_pitch_joint` |
| 右臂 | 4 | 同上（right） |

### ⚠️ 关键细节

**左右腿互为镜像**

左右腿的限位区间与旋转轴**互为镜像**，数值需各自独立读取：

| 关节 | 左 | 右 |
|---|---|---|
| `thigh_pitch` | `-1.5708 ~ 0.7854`，轴 `[0, 1, 0]` | `-0.7854 ~ 1.5708`，轴 `[0, -1, 0]` |
| `knee` | `0 ~ 1.2217`，轴 `[0, 1, 0]` | `-1.2217 ~ 0`，轴 `[0, -1, 0]` |
| `ankle_pitch` | `-0.4363 ~ 0.4363`，轴 `[0, 1, 0]` | `-0.4363 ~ 0.4363`，轴 `[0, -1, 0]` |

**关节限位与轴以本仓库的取值为权威。** 左右腿互为镜像，按"对称"假设硬编码会得到错误的关节参数。
手臂偏航同样各自取值：左 `-1.5708 ~ 0.7854`，右 `-0.7854 ~ 1.5708`。

---

## 目录结构

```
origo-description/
├── README.md
├── pyproject.toml
├── config/
│   ├── joints.yaml              # 关节定义：顺序 / 限位 / 轴 / 零位（V1、V2 共享）
│   ├── actuators.yaml           # V1 执行器参数：增益 / 力矩上限 / 电枢
│   ├── imu.yaml                 # IMU 安装位姿与 sensor 命名（V1、V2 共享）
│   └── origo_v2/
│       └── actuators.yaml       # V2 执行器参数：55 Nm / 25 Nm 模组
├── assets/origo/                # V1 机器人资产
│   ├── urdf/origo.urdf          # 源模型（22 连杆 / 21 关节）
│   ├── mjcf/origo.xml           # MuJoCo 模型（含 IMU site / sensor）
│   ├── meshes/                  # 22 个 STL
│   ├── tools/                   # 资产后处理（USD 执行器限制 / 摩擦覆盖）
│   └── usd/                     # Isaac Sim / Isaac Lab 资产
│       ├── config.yaml
│       └── configuration/       # base / physics / robot / sensor
├── assets/origo_v2/             # V2 机器人资产（无 USD）
│   ├── urdf/origo_v2.urdf
│   ├── mjcf/origo_v2.xml
│   └── meshes/                  # 与 V1 相同的 22 个 STL
├── src/origo_description/
│   ├── __init__.py              # 公开 API
│   ├── paths.py                 # 资产路径解析与机器人变体选择
│   ├── joints.py                # 关节定义加载
│   ├── actuators.py             # 执行器参数加载
│   └── imu.py                   # IMU 安装定义加载
└── tests/
```

> **当前状态**：V1 资产位于 `assets/origo/`，V2 资产位于 `assets/origo_v2/`；
> 参数与关节定义固化于 `config/` 与 `src/`。

### 资产命名

- `urdf` 与 `mjcf` 采用纯名称 `origo.urdf` / `origo.xml`，V2 为 `origo_v2.urdf` / `origo_v2.xml`，
  与 `paths.py` 按 `ASSET_NAME` 的解析一致。
- USD 资产采用统一名称 `origo_body_trainable_fullbody*.usd`，V2 暂未生成 USD。

### 根节点放置与场景几何

- `mjcf/origo.xml` 的根 body 置于站立高度：`<body name="base_link" pos="0 0 0.368">`。
  零关节角（腿伸直）时足端接触球的最低点恰好落在 `z = 0`，与 g1 的
  `<body name="pelvis" pos="0 0 0.793">` 采用同一约定。消费方直接使用模型默认位形时，
  机器人即为站在地面上的状态；URDF 无世界放置概念，不受此项影响。
- 机器人描述**不含地面等场景几何**，地面 / 地形由消费方的场景提供。
- 资产由生成器产出：`origo-rl-isaaclab/source/origo/origo/assets/origo/tools/build_trainable_origo.py`
  与 `origo-retarget/asset/robot/origo/tools/build_trainable_origo.py`。生成器从本仓库配置读取关节、
  执行器、初始状态、根站立高度和 IMU 定义；配套验证器检查 URDF/MJCF 与 manifest。
  上述生成器当前只处理 V1；V2 资产按 `config/origo_v2/actuators.yaml` 的模组差异由 V1 改写，尚未接入生成器。

### 三套格式的一致性

`urdf` / `mjcf` / `usd` 的关节顺序、限位与旋转轴一致，取值均以 `config/joints.yaml` 为准；
USD 由 `usd/config.yaml` 经 IsaacLab 的 `UrdfConverter` 从 `urdf/origo.urdf` 生成，
关节限位与驱动参数落在 `usd/configuration/origo_body_trainable_fullbody_physics.usd`。
V2 只有 `urdf` 与 `mjcf`，尚无 USD。

IMU 不在 URDF 与 USD 中表达：`urdf` 不写 sensor，`usd` 也不携带 IMU prim。
MuJoCo 侧由 `mjcf` 的 `imu` site 与 `imu_ang_vel` / `imu_lin_vel` / `imu_lin_acc` 提供；
Isaac Lab 侧由消费方用 `ImuCfg` 挂在 `base_link` 上，offset 取 `config/imu.yaml`。
因此新增或调整 IMU **不需要重新转换 USD**。

重新生成 USD（需 Isaac Sim 环境），**两步都要做**：

```bash
# 1) 按 usd/config.yaml 从 URDF 重新转换（相对路径以 usd/ 目录为基准）
cd assets/origo/usd
python - <<'PY'
import yaml
from isaaclab.app import AppLauncher
app = AppLauncher({"headless": True}).app
from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg
d = yaml.safe_load(open("config.yaml"))
jd = d.pop("joint_drive")
JD = UrdfConverterCfg.JointDriveCfg
cfg = UrdfConverterCfg(**d, joint_drive=JD(drive_type=jd["drive_type"], target_type=jd["target_type"],
                                          gains=JD.PDGainsCfg(**jd["gains"])))
UrdfConverter(cfg)
app.close()
PY

# 2) 重新施加执行器限制与实测摩擦覆盖 —— 转换会把它冲掉
cd ..
python tools/patch_usd_friction.py
```

`tools/patch_usd_friction.py` 把 21 个关节的 `drive:angular:physics:maxForce` 写为硬件
`effort_limit`（四个 25 Nm 关节 25，其余 10），`physxJoint:maxJointVelocity` 写为
`velocity_limit`（12.5663706144 rad/s）；同时把 `physxJoint:jointFriction` 与驱动器阻尼置 0，
并写回 `orig:measuredCoulombFrictionNm` / `orig:measuredViscousDampingNmSecPerRad`
（25 Nm 模组 `0.51 / 0.0432`，10 Nm 模组 `0.146 / 0.0306`）。
Isaac 侧的旧摩擦字段是无量纲系数，不能填 Nm 数值，故置 0，实测 SI 值由显式执行器施加。

### 接触参数（condim / friction）

- g1 的 xml 未写 `condim` 与 `friction`，即沿用 MuJoCo 默认值（`condim=3`、`friction="1 0.005 0.0001"`）。
- `mjcf/origo.xml` 显式写出同值，实际效果与 g1 一致。
- `config/joints.yaml` 的 `collision` 段是**消费方加载时的覆写规则**（`origo-rl-mjlab` 按它把非踝部
  几何降为 `condim=1`），不是对资产的要求；直接加载 `mjcf` 的消费方得到 MuJoCo 默认值。

### 初始姿态

`config/joints.yaml` 的 `initial_state` 用于训练 reset 与实机上电姿态，其 `base_position`
取该组关节角下足底恰好贴地的高度 `0.3617`；零关节角（腿伸直）的贴地高度为 `0.3680`，
即 `mjcf` 根 body 的 `pos`。

URDF 与 MJCF 都不含 keyframe，初始姿态只由 `config/joints.yaml` 定义、经
`INITIAL_BASE_POSITION` / `INITIAL_JOINT_POSITIONS` 读取，避免同一组数值在两处维护。

### IMU 定义

`config/imu.yaml` 是 IMU 安装位姿与 sensor 命名的唯一来源：

| 项 | 值 |
|---|---|
| site | `imu` |
| 父连杆 | `base_link` |
| `pos` | `[0.00760964037396047, -0.00000738329555537154, 0.0345123249482792]`（取 URDF `base_link` 惯性原点） |
| `quat_wxyz` | `[1, 0, 0, 0]`（IMU 坐标系与 `base_link` 对齐） |
| 更新率 | 200 Hz |
| 传感器 | `imu_ang_vel` / `imu_lin_vel` / `imu_lin_acc` |

`mjcf/origo.xml` 在 `base_link` 下写入 `<site name="imu">`，并在 `<sensor>` 中定义
`imu_quat`、`imu_ang_vel`、`imu_lin_vel` 和 `imu_lin_acc`。位置采用 URDF `base_link`
惯性原点这一工程约定，不表示传感器安装位置已经实测。

- `imu_ang_vel`：IMU 体系角速度，供策略的 `base_ang_vel` 使用。
- `imu_lin_vel`：仿真线速度，仅供 critic 或仿真验证；真实 IMU 不可测。
- `imu_lin_acc`：IMU 体系 proper acceleration；当前策略未使用。

Isaac Lab 侧不把 IMU 写进 USD，而是用 `ImuCfg` 挂在 `base_link`，offset 取 `config/imu.yaml`；
USD 仍由 URDF 转换得到，不需要为 IMU 重新生成。

部署侧 `origo-deploy` 另有观测/标定层约定：gyro 可经 0/20/40 ms 一阶低通，quaternion 可施加
pitch/roll 常值偏置。这些不属于资产描述，不应写入 `imu.yaml`；训练侧若要与某个部署模型
对齐，需在观测层单独复现。

`origo-retarget` 与 `origo-rl-isaaclab` 的资产生成器从 `config/imu.yaml` 读取同一安装定义；
`origo-pipeline` 的一致性检查会核对 site 位姿和 `framequat`、陀螺仪、速度计、加速度计名称。

---

## 使用方式

### 安装

```bash
# 使用 uv.lock 可复现安装项目及开发依赖
uv sync --extra dev

# 独立安装（不使用锁文件）
uv pip install -e .

# 或作为其他仓库的依赖（推荐）
# 在消费方 pyproject.toml 中：
#   dependencies = ["origo-description"]
#   [tool.uv.sources]
#   origo-description = { path = "../origo-description", editable = true }
```

### 选择机器人变体

默认加载 V1（`origo`）。切换到 V2 需在导入前设置环境变量：

```bash
ORIGO_ROBOT=origo_v2 python your_script.py
```

```python
import os
os.environ["ORIGO_ROBOT"] = "origo_v2"   # 必须在 import 之前

from origo_description import ROBOT_NAME, get_mjcf_path, get_effort_limit
ROBOT_NAME                    # "origo_v2"
get_mjcf_path()               # .../assets/origo_v2/mjcf/origo_v2.xml
get_effort_limit("left_knee_joint")        # 55.0
get_effort_limit("left_ankle_pitch_joint") # 25.0
```

V2 只覆盖 `config/origo_v2/actuators.yaml`；`joints.yaml` 与 `imu.yaml` 继续使用 `config/` 下的共享定义。
`ORIGO_ROBOT` 只允许字母、数字与下划线，未设置时行为与 V1 完全一致。

### 读取关节定义

```python
from origo_description import JOINT_NAMES, get_joint_limits, get_joint_axis

# 关节顺序 —— 策略输出维度的权威顺序
print(JOINT_NAMES)          # 21 个关节名，顺序固定

# 限位（弧度）
lower, upper = get_joint_limits("left_knee_joint")

# 旋转轴
axis = get_joint_axis("right_thigh_pitch_joint")   # [0, -1, 0]
```

### 读取执行器参数

```python
from origo_description import ACTUATOR_GROUPS, get_action_scale

for group in ACTUATOR_GROUPS:
    print(group.name, group.motor_model, group.stiffness, group.damping, group.effort_limit)

# 动作缩放（将策略输出映射为位置增量）
scale = get_action_scale("left_knee_joint")

# 硬件力矩与仿真力矩上限当前一致，分别读取便于一致性检查。
from origo_description import get_effort_limit, get_sim_effort_limit, get_velocity_limit
get_effort_limit("left_knee_joint")        # 25.0 Nm
get_effort_limit("left_ankle_pitch_joint") # 10.0 Nm
get_sim_effort_limit("left_ankle_pitch_joint") # 10.0 Nm
get_velocity_limit("left_knee_joint")      # 12.5663706144 rad/s
```

### 读取 IMU 定义

```python
from origo_description import (
    IMU_SITE_NAME, IMU_MOUNT_POS, IMU_MOUNT_QUAT_WXYZ,
    IMU_QUATERNION_SENSOR, IMU_GYRO_SENSOR,
    IMU_VELOCIMETER_SENSOR, IMU_ACCELEROMETER_SENSOR,
)

IMU_SITE_NAME            # "imu"
IMU_MOUNT_POS            # URDF base_link 惯性原点
IMU_MOUNT_QUAT_WXYZ      # (1.0, 0.0, 0.0, 0.0)
IMU_QUATERNION_SENSOR    # "imu_quat"
IMU_GYRO_SENSOR          # "imu_ang_vel"
IMU_VELOCIMETER_SENSOR   # "imu_lin_vel"
IMU_ACCELEROMETER_SENSOR # "imu_lin_acc"
```

### 资产路径

```python
from origo_description import (
    asset_root, get_urdf_path, get_mjcf_path, get_mesh_dir, get_usd_dir,
)

get_mjcf_path()   # -> Path('.../assets/origo/mjcf/origo.xml')
```

### 生成 MuJoCo spec

```python
from origo_description import get_mjcf_spec

spec = get_mjcf_spec()   # mujoco.MjSpec，网格已注入
```

---

## 变更流程

机器人描述的改动会影响全部消费方，因此：

1. 任何改动走 `dev -> PR -> main`
2. **关节顺序的改动属于破坏性变更**，必须同步 bump 次版本号，并在 PR 中列出受影响的仓库
3. 既有关节名保持稳定（见 `docs/naming.md` 的冻结清单）

---

## 许可证

Apache License 2.0。第三方组件见主仓库的 `THIRD_PARTY_NOTICES.md`。
