#!/usr/bin/env python3
"""把权威硬件执行器限制、速度限制和实测 SI 摩擦写回 USD。

重新生成 USD（IsaacLab 的 ``UrdfConverter``，见 ``assets/origo/usd/config.yaml``）
会丢掉本仓库 USD 中的实测摩擦覆盖：``physxJoint:jointFriction`` 与导入器 drive
damping 会回到 URDF 里的数值，``orig:measured*`` 属性会消失。
因此**每次重新转换之后都必须再运行本脚本一次**。

属性前缀 ``orig:`` 与本资产的既有取值一致；Isaac 侧的旧字段是无量纲系数，
不能填入 Nm 数值，故一律置 0，实测 SI 值由显式执行器施加。

用法（需 Isaac Sim / IsaacLab 环境）：

    python assets/origo/tools/patch_usd_friction.py
"""

import math
import re
from pathlib import Path

import yaml

from isaaclab.app import AppLauncher

app_launcher = AppLauncher({"headless": True})
simulation_app = app_launcher.app

from pxr import Sdf, Usd, UsdPhysics

ASSET_ROOT = Path(__file__).resolve().parents[1]
USD = ASSET_ROOT / "usd" / "origo_body_trainable_fullbody.usd"
ACTUATOR_CONFIG = yaml.safe_load(
    (ASSET_ROOT.parents[1] / "config" / "actuators.yaml").read_text(encoding="utf-8")
)


def actuator_for_joint(name: str) -> dict:
    groups = [
        group for group in ACTUATOR_CONFIG["actuator_groups"]
        if any(re.fullmatch(pattern, name) for pattern in group["patterns"])
    ]
    if len(groups) != 1:
        raise ValueError(f"{name} must match exactly one actuator group; got {len(groups)}")
    return groups[0]

stage = Usd.Stage.Open(str(USD))
if stage is None:
    raise RuntimeError(f"Cannot open {USD}")

count = 0
for prim in stage.Traverse():
    if not prim.IsA(UsdPhysics.RevoluteJoint):
        continue
    name = prim.GetName()
    actuator = actuator_for_joint(name)
    coulomb = float(actuator["coulomb_friction_nm"])
    viscous = float(actuator["viscous_damping_nm_s_per_rad"])

    prim.GetAttribute("drive:angular:physics:maxForce").Set(float(actuator["effort_limit"]))
    max_velocity = prim.GetAttribute("physxJoint:maxJointVelocity")
    if not max_velocity:
        max_velocity = prim.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float)
    max_velocity.Set(math.degrees(float(actuator["velocity_limit"])))

    legacy = prim.GetAttribute("physxJoint:jointFriction")
    if not legacy:
        legacy = prim.CreateAttribute("physxJoint:jointFriction", Sdf.ValueTypeNames.Float)
    legacy.Set(0.0)

    drive_damping = prim.GetAttribute("drive:angular:physics:damping")
    if drive_damping:
        drive_damping.Set(0.0)

    prim.CreateAttribute("orig:measuredCoulombFrictionNm", Sdf.ValueTypeNames.Float, custom=True).Set(coulomb)
    prim.CreateAttribute(
        "orig:measuredViscousDampingNmSecPerRad", Sdf.ValueTypeNames.Float, custom=True
    ).Set(viscous)
    count += 1

stage.GetRootLayer().Save()
print(f"ORIGO_USD_ACTUATOR_FRICTION_PATCH=PASS joints={count} force=hardware_limit velocity=velocity_limit legacy=0", flush=True)
simulation_app.close()
