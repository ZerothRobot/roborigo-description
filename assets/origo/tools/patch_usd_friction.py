#!/usr/bin/env python3
"""把实测 SI 摩擦语义写回 USD，并清零 PhysX 的旧摩擦字段。

重新生成 USD（IsaacLab 的 ``UrdfConverter``，见 ``assets/origo/usd/config.yaml``）
会丢掉本仓库 USD 中的实测摩擦覆盖：``physxJoint:jointFriction`` 与导入器 drive
damping 会回到 URDF 里的数值，``orig:measured*`` 属性会消失。
因此**每次重新转换之后都必须再运行本脚本一次**。

属性前缀 ``orig:`` 与本资产的既有取值一致；Isaac 侧的旧字段是无量纲系数，
不能填入 Nm 数值，故一律置 0，实测 SI 值由显式执行器施加。

用法（需 Isaac Sim / IsaacLab 环境）：

    python assets/origo/tools/patch_usd_friction.py
"""

from pathlib import Path

from isaaclab.app import AppLauncher

app_launcher = AppLauncher({"headless": True})
simulation_app = app_launcher.app

from pxr import Sdf, Usd, UsdPhysics

ASSET_ROOT = Path(__file__).resolve().parents[1]
USD = ASSET_ROOT / "usd" / "origo_body_trainable_fullbody.usd"

stage = Usd.Stage.Open(str(USD))
if stage is None:
    raise RuntimeError(f"Cannot open {USD}")

count = 0
for prim in stage.Traverse():
    if not prim.IsA(UsdPhysics.RevoluteJoint):
        continue
    name = prim.GetName()
    high = "thigh_pitch" in name or "knee" in name
    coulomb = 0.51 if high else 0.146
    viscous = 0.0432 if high else 0.0306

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
print(f"ORIGO_USD_FRICTION_PATCH=PASS joints={count} legacy=0 drive_damping=0 explicit_si_attrs=1", flush=True)
simulation_app.close()
