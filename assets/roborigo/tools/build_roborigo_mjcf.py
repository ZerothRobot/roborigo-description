# Copyright (c) 2026-2027 zh
"""从 RoboRigo URDF 生成权威 MJCF 与校验清单。

内容：
    由 assets/roborigo/urdf/roborigo.urdf 生成浮动基座 MJCF，写入
    IMU site/sensor 与关节电机，并刷新 manifest.json 与 SHA256SUMS.txt。

用法：
    python assets/roborigo/tools/build_roborigo_mjcf.py
"""

from __future__ import annotations

import hashlib
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import yaml


ASSET_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = Path(__file__).resolve().parents[3]
URDF_PATH = ASSET_ROOT / "urdf" / "roborigo.urdf"
MJCF_PATH = ASSET_ROOT / "mjcf" / "roborigo.xml"
TEMP_URDF_PATH = ASSET_ROOT / "_roborigo_import.urdf"
IMU_PATH = REPO_ROOT / "config" / "imu.yaml"
ROOT_STAND_HEIGHT = 0.368
COMPILER = (
    '<mujoco><compiler angle="radian" meshdir="." balanceinertia="true" '
    'discardvisual="false" fusestatic="false" strippath="false"/></mujoco>'
)


def _fmt(values) -> str:
    return " ".join(format(float(value), ".17g") for value in values)


def _restore_precision(root: ET.Element, model: mujoco.MjModel) -> None:
    body_ids = {model.body(i).name: i for i in range(1, model.nbody)}
    for body in root.findall(".//body"):
        body_id = body_ids.get(body.get("name"))
        if body_id is None:
            continue
        inertial = body.find("inertial")
        if inertial is None:
            continue
        inertial.attrib.clear()
        inertial.attrib.update(
            pos=_fmt(model.body_ipos[body_id]),
            quat=_fmt(model.body_iquat[body_id]),
            mass=format(float(model.body_mass[body_id]), ".17g"),
            diaginertia=_fmt(model.body_inertia[body_id]),
        )
    joint_ids = {
        model.joint(i).name: i for i in range(model.njnt)
        if model.jnt_type[i] != mujoco.mjtJoint.mjJNT_FREE
    }
    for joint in root.findall(".//joint"):
        joint_id = joint_ids.get(joint.get("name"))
        if joint_id is None:
            continue
        joint.set("pos", _fmt(model.jnt_pos[joint_id]))
        joint.set("axis", _fmt(model.jnt_axis[joint_id]))
        if model.jnt_limited[joint_id]:
            joint.set("range", _fmt(model.jnt_range[joint_id]))
        if model.jnt_actfrclimited[joint_id]:
            joint.set("actuatorfrcrange", _fmt(model.jnt_actfrcrange[joint_id]))
        joint.set("damping", format(float(model.dof_damping[model.jnt_dofadr[joint_id]]), ".17g"))
        joint.set("frictionloss", format(float(model.dof_frictionloss[model.jnt_dofadr[joint_id]]), ".17g"))


def _add_imu_and_motors(root: ET.Element, imu: dict) -> None:
    base = next(body for body in root.findall(".//body") if body.get("name") == "base_link")
    base.set("pos", f"0 0 {ROOT_STAND_HEIGHT}")
    if base.find("freejoint") is None:
        base.insert(0, ET.Element("freejoint", {"name": "floating_base_joint"}))
    ET.SubElement(
        base,
        "site",
        {
            "name": str(imu["name"]),
            "pos": _fmt(imu["pos"]),
            "quat": _fmt(imu["quat_wxyz"]),
        },
    )
    sensors = imu["sensors"]
    sensor = ET.SubElement(root, "sensor")
    ET.SubElement(sensor, "framequat", {"name": sensors["quaternion"], "objtype": "site", "objname": str(imu["name"])})
    ET.SubElement(sensor, "gyro", {"name": sensors["gyro"], "site": str(imu["name"])})
    ET.SubElement(sensor, "velocimeter", {"name": sensors["velocimeter"], "site": str(imu["name"])})
    ET.SubElement(sensor, "accelerometer", {"name": sensors["accelerometer"], "site": str(imu["name"])})
    actuators = ET.SubElement(root, "actuator")
    for joint in root.findall(".//joint"):
        name = joint.get("name")
        effort = joint.get("actuatorfrcrange")
        if not name or not effort:
            continue
        limit = float(effort.split()[1])
        ET.SubElement(
            actuators,
            "motor",
            {
                "name": f"{name}_motor",
                "joint": name,
                "gear": "1",
                "ctrllimited": "true",
                "ctrlrange": f"-{limit:g} {limit:g}",
                "forcelimited": "true",
                "forcerange": f"-{limit:g} {limit:g}",
            },
        )


def _label_geoms(root: ET.Element) -> None:
    for body in root.findall(".//body"):
        visuals = [geom for geom in body.findall("geom") if geom.get("contype") == "0"]
        for index, geom in enumerate(visuals):
            geom.set("group", "2")
            geom.set("name", f"{body.get('name')}_visual_{index}")
        collisions = [geom for geom in body.findall("geom") if geom.get("contype") != "0"]
        for index, geom in enumerate(collisions):
            geom.set("name", f"{body.get('name')}_collision_{index}")
            geom.set("rgba", "0.4 0.6 0.8 0.35")
            geom.set("density", "0")


def _refresh_integrity_metadata() -> None:
    manifest_path = ASSET_ROOT / "manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    manifest["urdf_sha256"] = hashlib.sha256(URDF_PATH.read_bytes()).hexdigest()
    manifest["mjcf"] = MJCF_PATH.relative_to(ASSET_ROOT).as_posix()
    manifest["mjcf_sha256"] = hashlib.sha256(MJCF_PATH.read_bytes()).hexdigest()
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    checksum_path = ASSET_ROOT / "SHA256SUMS.txt"
    files = sorted(
        path for path in ASSET_ROOT.rglob("*")
        if path.is_file() and path not in (checksum_path, TEMP_URDF_PATH)
        and "__pycache__" not in path.parts
    )
    lines = [f"{hashlib.sha256(path.read_bytes()).hexdigest()}  {path.relative_to(ASSET_ROOT).as_posix()}" for path in files]
    checksum_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    text = URDF_PATH.read_text(encoding="utf-8-sig")
    text = re.sub(r"<mujoco>.*?</mujoco>", "", text, flags=re.DOTALL)
    text = text.replace('filename="../meshes/', 'filename="meshes/')
    text = re.sub(r"(<robot\b[^>]*>)", rf"\1\n{COMPILER}", text, count=1)
    if COMPILER not in text:
        raise RuntimeError("未能在 URDF 中插入 MuJoCo 编译器配置")
    TEMP_URDF_PATH.write_text(text, encoding="utf-8")
    MJCF_PATH.parent.mkdir(parents=True, exist_ok=True)
    try:
        source = mujoco.MjModel.from_xml_path(str(TEMP_URDF_PATH))
        if source.njnt != 21 or source.nbody != 23:
            raise RuntimeError(f"URDF 拓扑异常：njnt={source.njnt}, nbody={source.nbody}")
        mujoco.mj_saveLastXML(str(MJCF_PATH), source)
        root = ET.parse(MJCF_PATH).getroot()
        root.find("compiler").set("meshdir", "../meshes")
        for mesh in root.find("asset").findall("mesh"):
            mesh.set("file", Path(mesh.get("file", "")).name)
        _restore_precision(root, source)
        imu = yaml.safe_load(IMU_PATH.read_text(encoding="utf-8"))["imu"]
        _add_imu_and_motors(root, imu)
        _label_geoms(root)
        option = ET.Element("option", {"timestep": "0.005", "gravity": "0 0 -9.81", "integrator": "implicitfast"})
        default = ET.Element("default")
        ET.SubElement(default, "joint", {"damping": "0", "frictionloss": "0"})
        ET.SubElement(default, "geom", {"condim": "3", "friction": "1 0.005 0.0001"})
        compiler = root.find("compiler")
        if compiler is None:
            raise RuntimeError("生成的 MJCF 缺少 compiler 节点")
        children = list(root)
        root.insert(children.index(compiler) + 1, option)
        root.insert(children.index(compiler) + 2, default)
        ET.indent(root, space="  ")
        MJCF_PATH.write_text(ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")
        converted = mujoco.MjModel.from_xml_path(str(MJCF_PATH))
        if converted.njnt != 22 or converted.nbody != 23 or converted.nu != 21:
            raise RuntimeError(f"生成模型拓扑异常：njnt={converted.njnt}, nbody={converted.nbody}, nu={converted.nu}")
        if not np.isclose(converted.body_mass.sum(), source.body_mass.sum(), rtol=0.0, atol=1e-10):
            raise RuntimeError("转换前后总质量不一致")
    finally:
        TEMP_URDF_PATH.unlink(missing_ok=True)
    _refresh_integrity_metadata()
    print(f"Generated {MJCF_PATH}: {converted.nbody} bodies, {converted.nu} motors, {converted.body_mass.sum():.9f} kg")


if __name__ == "__main__":
    main()
