# roborigo-description

**RoboRigo 机器人描述的权威来源。**

本仓库定义 RoboRigo 人形机器人的几何、运动学与执行器参数。
`roborigo-retarget`、`roborigo-rl-mjlab`、`roborigo-rl-isaaclab`、`roborigo-deploy`
均从本仓库消费机器人描述。

---

## 为什么必须有这个仓库

本仓库为所有消费方提供三处一致的基准：

- 关节**顺序**一致 → 策略输出的动作映射到正确的关节
- 关节**限位**一致 → 训练时合法的姿态在实机上同样合法
- 执行器**增益**一致 → 策略从仿真到实机的表现保持一致

描述一旦出现分歧，问题会以「仿真能跑、实机表现偏离」的形式静默出现，
成为 sim2real 中排查成本最高的一类 bug。

**因此：出现偏差时以本仓库的取值为准。**

---

## 机器人规格

| 项 | 值 |
|---|---|
| 自由度 | **21**（12 腿 + 1 躯干 + 8 臂） |
| 连杆 | 22（`base_link` + 21 个运动连杆） |
| 关节类型 | 全部为铰链关节（hinge）；MJCF 另含 1 个浮动基座 |
| 整机质量 | 9.547509587 kg（URDF 求和） |
| 执行器 | 6 个 25 Nm 峰值模组、15 个 10 Nm 峰值模组（以 URDF 为准） |
| 关节命名 | `<side>_<link>_<joint>`，如 `left_thigh_pitch_joint` |
| 资产格式 | URDF（源）/ MJCF（MuJoCo）/ STL 网格 |

### 电机映射

| 模组 | 装机关节 | 数量 |
|---|---|---:|
| 25 Nm | `left/right_thigh_pitch_joint`、`left/right_thigh_roll_joint`、`left/right_knee_joint` | 6 |
| 10 Nm | `thigh_yaw`、`ankle_pitch`、`ankle_roll`、`torso`、两臂 4×2 | 15 |

URDF 中 25 Nm 关节与大部分 10 Nm 关节的 `velocity` 为 `24 rad/s`，踝关节为 `12 rad/s`。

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
| `thigh_roll` | `-0.3491 ~ 0.7854`，轴 `[1, 0, 0]` | `-0.7854 ~ 0.3491`，轴 `[1, 0, 0]` |
| `knee` | `0 ~ 1.2217`，轴 `[0, 1, 0]` | `-1.2217 ~ 0`，轴 `[0, -1, 0]` |
| `ankle_pitch` | `-0.4363 ~ 0.4363`，轴 `[0, 1, 0]` | `-0.4363 ~ 0.4363`，轴 `[0, -1, 0]` |

**关节限位与轴以 `config/joints.yaml` 的取值为权威。** 按「对称」假设硬编码会得到错误的关节参数。
手臂偏航同样各自取值：左 `-1.5708 ~ 0.7854`，右 `-0.7854 ~ 1.5708`。

---

## 目录结构

```
roborigo-description/
├── README.md
├── pyproject.toml
├── config/
│   ├── joints.yaml              # 关节定义：顺序 / 限位 / 轴 / 初始姿态 / 碰撞
│   ├── actuators.yaml           # 执行器参数：增益 / 力矩上限 / 电枢 / 摩擦
│   └── imu.yaml                 # IMU 安装位姿与 sensor 命名
├── assets/roborigo/
│   ├── urdf/roborigo.urdf       # 源模型（22 连杆 / 21 关节）
│   ├── mjcf/roborigo.xml        # 由 URDF 生成的 MuJoCo 模型
│   ├── meshes/                  # 22 个 STL
│   ├── evidence/                # CAD 提取与核验证据
│   ├── tools/build_roborigo_mjcf.py
│   ├── manifest.json            # 源文件、URDF、MJCF 与网格哈希
│   ├── SHA256SUMS.txt           # 资产包校验清单
│   ├── joint_mapping.csv
│   ├── preview.png
│   └── README.txt               # 交付说明
└── src/roborigo_description/
    ├── __init__.py              # 公开 API
    ├── paths.py                 # 资产路径解析
    ├── joints.py                # 关节定义加载
    ├── actuators.py             # 执行器参数加载
    └── imu.py                   # IMU 安装定义加载
```

### 资产命名

- `urdf` 与 `mjcf` 采用纯名称 `roborigo.urdf` / `roborigo.xml`，与 `paths.py` 按 `ASSET_NAME` 的解析一致。
- 本仓库不随资产提交 USD；Isaac Lab 侧由消费方从 `urdf/roborigo.urdf` 转换。

### MJCF 生成

`assets/roborigo/tools/build_roborigo_mjcf.py` 从权威 URDF 生成 `mjcf/roborigo.xml`：

- 保留 22 个连杆与 21 个铰链关节，为 `base_link` 添加浮动基座；
- 根 body 置于站立高度 `pos="0 0 0.368"`，零关节角时足端最低点落在 `z = 0`；
- 写入 `imu` site 与 `imu_quat` / `imu_ang_vel` / `imu_lin_vel` / `imu_lin_acc` 传感器；
- 按 URDF `limit` 写入 21 个关节电机；
- 刷新 `manifest.json` 与 `SHA256SUMS.txt`。

```bash
python assets/roborigo/tools/build_roborigo_mjcf.py
```

### 初始姿态

`config/joints.yaml` 的 `initial_state` 用于训练 reset 与实机上电姿态，其 `base_position`
取该组关节角下足底恰好贴地的高度 `0.3617`；零关节角（腿伸直）的贴地高度为 `0.3680`，
即 `mjcf` 根 body 的 `pos`。

URDF 与 MJCF 都不含 keyframe，初始姿态只由 `config/joints.yaml` 定义、经
`INITIAL_BASE_POSITION` / `INITIAL_JOINT_POSITIONS` 读取。

### IMU 定义

`config/imu.yaml` 是 IMU 安装位姿与 sensor 命名的唯一来源：

| 项 | 值 |
|---|---|
| site | `imu` |
| 父连杆 | `base_link` |
| `pos` | `[0.00760964037396047, -0.00000738329555537154, 0.0345123249482792]` |
| `quat_wxyz` | `[1, 0, 0, 0]`（IMU 坐标系与 `base_link` 对齐） |
| 更新率 | 200 Hz |
| 传感器 | `imu_ang_vel` / `imu_lin_vel` / `imu_lin_acc` |

位置取 URDF `base_link` 惯性原点这一工程约定，不表示传感器安装位置已经实测。

### 接触参数

- MJCF 默认值为 `condim=3`、`friction="1 0.005 0.0001"`。
- `config/joints.yaml` 的 `collision` 段是消费方加载时的覆写规则
  （`roborigo-rl-mjlab` 按它把非踝部几何降为 `condim=1`），不是对资产的要求。

### 已知差异

`config/actuators.yaml` 的执行器分组仍按 4 个 25 Nm / 17 个 10 Nm、`velocity_limit = 12.5663706144`
记录；当前 URDF 记录为 6 个 25 Nm / 15 个 10 Nm，25 Nm 与非踝部 10 Nm 关节速度为 `24 rad/s`、
踝关节为 `12 rad/s`。两者需要在一次独立的参数变更中对齐，未在本仓库的命名迁移中调整。

---

## 使用方式

### 安装

```bash
uv sync --extra dev

# 独立安装（不使用锁文件）
uv pip install -e .

# 作为其他仓库的依赖（推荐）
# 在消费方 pyproject.toml 中：
#   dependencies = ["roborigo-description"]
#   [tool.uv.sources]
#   roborigo-description = { path = "../roborigo-description", editable = true }
```

### 环境变量

| 变量 | 作用 | 默认值 |
|---|---|---|
| `ROBORIGO_ROBOT` | 资产目录名 | `roborigo` |
| `ROBORIGO_ASSET_ROOT` | 资产根目录 | 仓库内 `assets/` |

环境变量须在 `import roborigo_description` 之前设置。

### 读取关节与执行器

```python
from roborigo_description import (
    JOINT_NAMES, get_joint_limits, get_joint_axis,
    get_effort_limit, get_sim_effort_limit, get_velocity_limit,
    get_action_scale, get_gains,
)

print(len(JOINT_NAMES))                      # 21，顺序固定
get_joint_limits("left_knee_joint")           # (0.0, 1.2217)
get_joint_axis("right_thigh_pitch_joint")     # [0.0, -1.0, 0.0]
get_effort_limit("left_knee_joint")           # 25.0
get_effort_limit("left_ankle_pitch_joint")    # 10.0
get_action_scale("left_knee_joint")           # 0.125
```

### 读取 IMU 定义

```python
from roborigo_description import (
    IMU_SITE_NAME, IMU_MOUNT_POS, IMU_MOUNT_QUAT_WXYZ,
    IMU_QUATERNION_SENSOR, IMU_GYRO_SENSOR,
    IMU_VELOCIMETER_SENSOR, IMU_ACCELEROMETER_SENSOR,
)

IMU_SITE_NAME            # "imu"
IMU_MOUNT_POS            # URDF base_link 惯性原点
IMU_QUATERNION_SENSOR    # "imu_quat"
```

### 资产路径与 MuJoCo spec

```python
from roborigo_description import get_urdf_path, get_mjcf_path, get_mesh_dir, get_mjcf_spec

get_urdf_path()   # .../assets/roborigo/urdf/roborigo.urdf
get_mjcf_path()   # .../assets/roborigo/mjcf/roborigo.xml
get_mesh_dir()    # .../assets/roborigo/meshes

spec = get_mjcf_spec()   # mujoco.MjSpec，网格已注入
```

---

## 变更流程

机器人描述的改动会影响全部消费方，因此：

1. 任何改动走 `dev -> PR -> main`
2. **关节顺序的改动属于破坏性变更**，必须同步 bump 次版本号，并在 PR 中列出受影响的仓库
3. 既有关节名保持稳定

---

## 许可证

Apache License 2.0。第三方组件见主仓库的 `THIRD_PARTY_NOTICES.md`。
