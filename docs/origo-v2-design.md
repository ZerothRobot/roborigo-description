# Origo V2 描述变体设计

本文件定义 Origo V2 在 `origo-description` 中的接入方式。V2 与 V1 的差异限定在执行器模组，
关节拓扑、连杆几何、IMU 安装保持不变。

---

## 1. 目标

- 在保留 V1 现有取值与行为的前提下，新增 `origo_v2` 机器人变体。
- V2 的 4 个腿部大关节改用 55 Nm 模组，其余 17 个关节改用 25 Nm 模组。
- 机器人变体通过 `ORIGO_ROBOT` 环境变量选择，默认 `origo`（V1），不影响现有消费方。

---

## 2. 模组映射

| 执行器组 | 关节 | V1 模组 | V2 模组 | V2 `effort_limit` |
|---|---|---|---:|---:|
| `leg` | 左右 `thigh_pitch`、`knee`，共 4 个 | 25 Nm | 55 Nm | 55 |
| `lateral` | 左右 `thigh_roll`、`thigh_yaw`、`torso`，共 5 个 | 10 Nm | 25 Nm | 25 |
| `ankle` | 左右 `ankle_pitch`、`ankle_roll`，共 4 个 | 10 Nm | 25 Nm | 25 |
| `arm` | 左右手臂与肘部，共 8 个 | 10 Nm | 25 Nm | 25 |

`effort_limit_sim` 与 `effort_limit` 保持一致。全部模组额定负载转速为 120 rpm，
`velocity_limit` 维持 `12.5663706144 rad/s`。

---

## 3. 配置布局

V1 的 `config/{joints,actuators,imu}.yaml` 保持原位不动，V2 只提供发生差异的文件：

```
config/
├── joints.yaml              # 共享：关节顺序 / 限位 / 轴
├── actuators.yaml           # V1 执行器参数
├── imu.yaml                 # 共享：IMU 安装位姿
└── origo_v2/
    └── actuators.yaml       # V2 执行器参数
```

`paths.get_config_path()` 的解析顺序：

1. `config/<ORIGO_ROBOT>/<文件名>`（存在时）
2. `config/<文件名>`（回退到共享配置）

选型在导入时完成，消费方必须在 `import origo_description` 之前设置 `ORIGO_ROBOT`。

资产目录按机器人名分离：

```
assets/
├── origo/                   # V1（保持不变）
└── origo_v2/
    ├── urdf/origo_v2.urdf
    ├── mjcf/origo_v2.xml
    └── meshes/              # 与 V1 相同的 22 个 STL
```

V2 未生成 USD。Isaac Lab 接入需要后续用 `UrdfConverter` 重新转换。

---

## 4. 参数取值

### 4.1 55 Nm 模组

来源：`origo-hardware/元点电机底层控制_20260823/电机手册2.png`。

| 项 | 值 |
|---|---|
| 额定扭矩 | 17 N·m |
| 峰值扭矩（@3 s） | 55 N·m |
| 额定负载转速 | 120 rpm |
| 峰值扭矩下最大转速 | 80 rpm |
| 最大空载转速 | 192 rpm |
| 减速比 | 36 |
| 额定相电流 | 7 Arms |
| 峰值相电流 | 27.65 Apeak |
| 额定母线电流 | 6.07 A |
| 额定输出功率 | 214 W |
| 额定点效率 | ≥69% |
| 转矩系数 | 1.2 N·m/Arms |
| 重量 | 525 g |
| 尺寸 | ø63 × 52 mm |

手册未给出：极对数、线电阻、线电感、反电动势常数、转子惯量、静摩擦与粘性摩擦。
`motor_specs.55Nm` 只记录手册可查字段，其余字段不写入，避免推测值进入仿真。

### 4.2 系统辨识参数

| 参数 | V2 取值 | 说明 |
|---|---|---|
| `armature` | 0.02649 | 17 个 25 Nm 关节取自 25 Nm 实测值；4 个 55 Nm 关节暂无辨识数据，沿用 25 Nm 值 |
| `coulomb_friction_nm` | 0.51 | 同上 |
| `viscous_damping_nm_s_per_rad` | 0.0432 | 同上 |
| `stiffness` / `damping` | 沿用 V1 各组 | 控制增益按关节角色整定，不随模组更换 |
| `action_scale` | 沿用 V1 各组 | 部署契约，不由模组规格推导 |

55 Nm 关节的惯量与摩擦必须在实机系统辨识后更新，当前取值仅为可运行占位。

---

## 5. 资产改动

URDF 与 MJCF 相对 V1 的差异：

- 4 个大关节 `effort` / `ctrlrange` / `forcerange` 由 25 改为 55。
- 其余 17 个关节由 10 改为 25。
- 全部关节 `dynamics friction` 改为 0.51、`damping` 改为 0.0432。
- MJCF 关节 `armature` 改为 0.02649，`damping` 改为 0.0432，`frictionloss` 改为 0.51。
- 模型名改为 `origo_v2`。

---

## 6. 兼容性

- `ORIGO_ROBOT` 未设置时行为与改动前完全一致。
- `origo-pipeline/scripts/check_description.py` 仍只校验 V1，`assets/origo_v2` 不在其扫描范围内。
- `origo-retarget`、`origo-rl-mjlab`、`origo-rl-isaaclab`、`origo-deploy` 的资产副本不在本次改动范围。

---

## 7. 验证

- `ORIGO_ROBOT=origo_v2` 下 `MOTOR_SPECS`、`EFFORT_LIMIT_BY_JOINT`、`VELOCITY_LIMIT_BY_JOINT` 取值符合第 2 节。
- `get_mjcf_spec()` 可编译 V2 MJCF。
- XML 解析通过，关节顺序与 V1 一致。
