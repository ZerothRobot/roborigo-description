"""IMU 安装定义。

本模块从 ``config/imu.yaml`` 读取 IMU 相对父连杆的安装位姿与 sensor 命名，
供 MJCF 生成、Isaac Lab 的 ``ImuCfg`` 以及部署侧换算共同使用。
"""

from __future__ import annotations

from dataclasses import dataclass

import yaml

from .paths import get_config_path

__all__ = [
    "ImuDef",
    "IMU",
    "IMU_SITE_NAME",
    "IMU_PARENT_LINK",
    "IMU_MOUNT_POS",
    "IMU_MOUNT_QUAT_WXYZ",
    "IMU_UPDATE_RATE_HZ",
    "IMU_QUATERNION_SENSOR",
    "IMU_GYRO_SENSOR",
    "IMU_VELOCIMETER_SENSOR",
    "IMU_ACCELEROMETER_SENSOR",
    "get_imu",
]


@dataclass(frozen=True)
class ImuDef:
    """IMU 安装定义。

    ``pos`` 与 ``quat_wxyz`` 均为 IMU 坐标系相对 ``parent_link`` 的位姿；
    四元数顺序为 ``wxyz``。
    """

    name: str
    parent_link: str
    pos: tuple[float, float, float]
    quat_wxyz: tuple[float, float, float, float]
    update_rate_hz: float
    quaternion_sensor: str
    gyro_sensor: str
    velocimeter_sensor: str
    accelerometer_sensor: str


def _vec3(values: list[float], field: str) -> tuple[float, float, float]:
    if len(values) != 3:
        raise ValueError(f"imu.{field} 需要 3 个分量，实际为 {len(values)}")
    return (float(values[0]), float(values[1]), float(values[2]))


def _vec4(values: list[float], field: str) -> tuple[float, float, float, float]:
    if len(values) != 4:
        raise ValueError(f"imu.{field} 需要 4 个分量，实际为 {len(values)}")
    return (float(values[0]), float(values[1]), float(values[2]), float(values[3]))


def _load() -> ImuDef:
    raw = yaml.safe_load(get_config_path("imu.yaml").read_text(encoding="utf-8"))
    if not isinstance(raw, dict) or "imu" not in raw:
        raise ValueError("imu.yaml 缺少顶层 imu 段")
    imu = raw["imu"]
    sensors = imu["sensors"]
    return ImuDef(
        name=str(imu["name"]),
        parent_link=str(imu["parent_link"]),
        pos=_vec3(imu["pos"], "pos"),
        quat_wxyz=_vec4(imu["quat_wxyz"], "quat_wxyz"),
        update_rate_hz=float(imu["update_rate_hz"]),
        quaternion_sensor=str(sensors["quaternion"]),
        gyro_sensor=str(sensors["gyro"]),
        velocimeter_sensor=str(sensors["velocimeter"]),
        accelerometer_sensor=str(sensors["accelerometer"]),
    )


IMU = _load()
IMU_SITE_NAME = IMU.name
IMU_PARENT_LINK = IMU.parent_link
IMU_MOUNT_POS = IMU.pos
IMU_MOUNT_QUAT_WXYZ = IMU.quat_wxyz
IMU_UPDATE_RATE_HZ = IMU.update_rate_hz
IMU_QUATERNION_SENSOR = IMU.quaternion_sensor
IMU_GYRO_SENSOR = IMU.gyro_sensor
IMU_VELOCIMETER_SENSOR = IMU.velocimeter_sensor
IMU_ACCELEROMETER_SENSOR = IMU.accelerometer_sensor


def get_imu() -> ImuDef:
    """返回 IMU 安装定义。"""
    return IMU
