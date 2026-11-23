"""关节定义。

本模块从 ``config/joints.yaml`` 加载关节定义。该 YAML 是关节名、顺序、
限位、旋转轴的权威来源。

⚠️ 左右腿互为镜像，限位与轴必须独立读取，不得假设对称。
"""

from __future__ import annotations

import functools
from dataclasses import dataclass
from typing import Any

import yaml

from .paths import get_config_path

__all__ = [
    "JointDef",
    "JOINTS",
    "JOINT_NAMES",
    "JOINT_INDEX",
    "NUM_JOINTS",
    "get_joint",
    "get_joint_limits",
    "get_joint_axis",
    "joint_index",
    "INITIAL_BASE_POSITION",
    "INITIAL_JOINT_POSITIONS",
    "COLLISION_CFG",
    "SOFT_JOINT_POS_LIMIT_FACTOR",
    "ROOT_STAND_HEIGHT",
    "limb_joints",
]


@dataclass(frozen=True)
class JointDef:
    """单个关节的定义。"""

    name: str
    group: str
    lower: float
    upper: float
    axis: tuple[float, float, float]

    @property
    def range(self) -> tuple[float, float]:
        """返回 ``(lower, upper)``。"""
        return (self.lower, self.upper)

    def clamp(self, value: float) -> float:
        """将值截断到本关节的限位区间内。"""
        return max(self.lower, min(self.upper, value))


@functools.lru_cache(maxsize=1)
def _load() -> dict[str, Any]:
    with get_config_path("joints.yaml").open(encoding="utf-8") as fh:
        return yaml.safe_load(fh)


@functools.lru_cache(maxsize=1)
def _joints() -> tuple[JointDef, ...]:
    data = _load()
    return tuple(
        JointDef(
            name=j["name"],
            group=j["group"],
            lower=float(j["lower"]),
            upper=float(j["upper"]),
            axis=tuple(float(a) for a in j["axis"]),  # type: ignore[arg-type]
        )
        for j in data["joints"]
    )


JOINTS: tuple[JointDef, ...] = _joints()
"""全部关节，顺序即权威顺序。"""

JOINT_NAMES: tuple[str, ...] = tuple(j.name for j in JOINTS)
"""关节名，顺序与策略输出 / 观测维度一致。"""

JOINT_INDEX: dict[str, int] = {name: i for i, name in enumerate(JOINT_NAMES)}
"""关节名 → 索引。"""

NUM_JOINTS: int = len(JOINTS)


def get_joint(name: str) -> JointDef:
    """按名获取关节定义。"""
    try:
        return JOINTS[JOINT_INDEX[name]]
    except KeyError:
        raise KeyError(
            f"未知关节：{name!r}\n可用关节：{', '.join(JOINT_NAMES)}"
        ) from None


def get_joint_limits(name: str) -> tuple[float, float]:
    """返回关节限位 ``(lower, upper)``，单位弧度。"""
    return get_joint(name).range


def get_joint_axis(name: str) -> tuple[float, float, float]:
    """返回关节旋转轴。"""
    return get_joint(name).axis


def joint_index(name: str) -> int:
    """返回关节在权威顺序中的索引。"""
    return JOINT_INDEX[name]


def limb_joints(group: str) -> tuple[JointDef, ...]:
    """按部位筛选关节。

    可用 group：``leg_left`` / ``leg_right`` / ``torso`` / ``arm_left`` / ``arm_right``
    """
    return tuple(j for j in JOINTS if j.group == group)


# ---------------------------------------------------------------- 初始姿态

def _initial_state() -> dict[str, Any]:
    return _load()["initial_state"]


INITIAL_BASE_POSITION: tuple[float, float, float] = tuple(  # type: ignore[assignment]
    _initial_state()["base_position"]
)
"""初始基座位置 ``(x, y, z)``，单位米。"""

INITIAL_JOINT_POSITIONS: dict[str, float] = dict(
    _initial_state().get("joint_positions") or {}
)
"""初始关节位置。未列出的关节视为 0。"""


# ---------------------------------------------------------------- 碰撞与限位

COLLISION_CFG: dict[str, Any] = dict(_load()["collision"])
"""碰撞配置（几何匹配、接触维度、摩擦）。"""

SOFT_JOINT_POS_LIMIT_FACTOR: float = float(_load()["soft_joint_pos_limit_factor"])
"""软限位系数：仿真中生效的限位 = 名义限位 × 本系数。"""


ROOT_STAND_HEIGHT: float = float(_load().get("root_stand_height", 0.368))
"""零关节角下 MJCF 根 body 的站立高度，单位米。"""
