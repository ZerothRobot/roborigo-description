# origo-description

**Origo 机器人描述。**

本仓库定义 Origo 人形机器人的几何、运动学与执行器参数。
`origo-retarget`、`origo-rl-mjlab`、`origo-rl-isaaclab`、`origo-deploy`
**全部**从本仓库消费机器人描述。

---

## 为什么必须有这个仓库

本仓库为所有消费方提供三处一致的基准：

- 关节**顺序**一致 → 策略输出的动作映射到正确的关节
- 关节**限位**一致 → 训练时合法的姿态在实机上同样合法
- 执行器**增益**一致 → 策略从仿真到实机的表现保持一致

描述一旦分叉，问题会以"仿真能跑、实机表现偏离"的形式静默出现，
成为 sim2real 中排查成本最高的一类 bug。

**因此：出现偏差时以本仓库的取值为准。**

---

## 机器人规格

| 项 | 值 |
|---|---|
| 自由度 | **21**（12 腿 + 1 躯干 + 8 臂） |
| 关节类型 | 全部为铰链关节（hinge），另有 1 个浮动基座 |
| 执行器 | 模块化关节模组，分 4 组参数 |
| 关节命名 | `<side>_<link>_<joint>`，如 `left_thigh_pitch_joint` |
| 资产格式 | URDF（源）/ MJCF（MuJoCo）/ USD（Isaac） |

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

**关节限位与轴一律从本仓库读取。** 左右腿互为镜像，按"对称"假设硬编码会得到错误的关节参数。
手臂偏航同样各自取值：左 `-1.5708 ~ 0.7854`，右 `-0.7854 ~ 1.5708`。

---

## 目录结构

```
origo-description/
├── README.md
├── pyproject.toml
├── config/
│   ├── joints.yaml              # 关节定义：顺序 / 限位 / 轴 / 零位
│   └── actuators.yaml           # 执行器参数：增益 / 力矩上限 / 电枢
├── assets/origo/                # 机器人资产
│   ├── urdf/origo.urdf          # 源模型（22 连杆 / 21 关节）
│   ├── mjcf/origo.xml           # MuJoCo 模型
│   ├── meshes/                  # 22 个 STL
│   └── usd/                     # Isaac Sim / Isaac Lab 资产
│       ├── config.yaml
│       └── configuration/       # base / physics / robot / sensor
├── src/origo_description/
│   ├── __init__.py              # 公开 API
│   ├── paths.py                 # 资产路径解析
│   ├── joints.py                # 关节定义加载
│   └── actuators.py             # 执行器参数加载
└── tests/
```

> **当前状态**：资产位于 `assets/origo/`，参数与关节定义固化于 `config/` 与 `src/`。

### 资产命名

- `urdf` 与 `mjcf` 采用纯名称 `origo.urdf` / `origo.xml`，与 `paths.py` 的解析一致。
- USD 资产采用统一名称 `origo_body_trainable_fullbody*.usd`。

### 已知差异：USD 的手臂偏航 ROM

`usd/` 编码的手臂偏航限位为较窄值（左右 `arm_yaw_joint` 均为 `±0.7854`），
而 `config/joints.yaml` 与 `urdf` / `mjcf` 采用放宽后的权威值：

| 关节 | 权威值 | USD 现值 |
|---|---|---|
| `left_arm_yaw_joint` | `-1.5708 ~ 0.7854` | `-0.7854 ~ 0.7854` |
| `right_arm_yaw_joint` | `-0.7854 ~ 1.5708` | `-0.7854 ~ 0.7854` |

**待办**：在具备 Isaac Sim / OpenUSD 的环境重新生成 USD，使三套格式一致。

---

## 使用方式

### 安装

```bash
# 独立安装
uv pip install -e .

# 或作为其他仓库的依赖（推荐）
# 在消费方 pyproject.toml 中：
#   dependencies = ["origo-description"]
#   [tool.uv.sources]
#   origo-description = { path = "../origo-description", editable = true }
```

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
    print(group.name, group.stiffness, group.damping, group.effort_limit)

# 动作缩放（将策略输出映射为位置增量）
scale = get_action_scale("left_knee_joint")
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

机器人描述的改动会影响**全部**消费方，因此：

1. 任何改动走 `dev -> PR -> main`
2. **关节顺序的改动属于破坏性变更**，必须同步 bump 次版本号，并在 PR 中列出受影响的仓库
3. 既有关节名保持稳定（见 `docs/naming.md` 的冻结清单）
4. 改动后运行 `python -m origo_description.validate` 校验 URDF/MJCF 一致性

---

## 许可证

Apache License 2.0。第三方组件见主仓库的 `THIRD_PARTY_NOTICES.md`。
