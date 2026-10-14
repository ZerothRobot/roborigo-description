"""执行器参数。

本模块从 ``config/actuators.yaml`` 加载模块化关节模组的参数。

⚠️ 这些数值直接决定策略能否从仿真迁移到实机。
   修改前必须做系统辨识（sysID）验证，不得凭手感调整。
"""

from __future__ import annotations

import functools
import re
from dataclasses import dataclass
from typing import Any

import yaml

from .joints import JOINT_NAMES
from .paths import get_config_path

__all__ = [
    "ActuatorGroup",
    "ACTUATOR_GROUPS",
    "get_actuator_group",
    "get_gains",
    "get_action_scale",
    "ACTION_SCALE",
    "ACTION_SCALE_BY_JOINT",
    "HARDWARE_NOTES",
]


@dataclass(frozen=True)
class ActuatorGroup:
    """一组共享参数的执行器。"""

    name: str
    patterns: tuple[str, ...]
    stiffness: float
    damping: float
    effort_limit: float
    armature: float
    action_scale: float

    def matches(self, joint_name: str) -> bool:
        """判断某关节是否属于本组。"""
        return any(re.fullmatch(p, joint_name) for p in self.patterns)


@functools.lru_cache(maxsize=1)
def _load() -> dict[str, Any]:
    with get_config_path("actuators.yaml").open(encoding="utf-8") as fh:
        return yaml.safe_load(fh)


@functools.lru_cache(maxsize=1)
def _groups() -> tuple[ActuatorGroup, ...]:
    return tuple(
        ActuatorGroup(
            name=g["name"],
            patterns=tuple(g["patterns"]),
            stiffness=float(g["stiffness"]),
            damping=float(g["damping"]),
            effort_limit=float(g["effort_limit"]),
            armature=float(g["armature"]),
            action_scale=float(g["action_scale"]),
        )
        for g in _load()["actuator_groups"]
    )


ACTUATOR_GROUPS: tuple[ActuatorGroup, ...] = _groups()
"""全部执行器组。"""

HARDWARE_NOTES: dict[str, Any] = dict(_load().get("hardware_notes") or {})
"""硬件备注，供硬件与部署仓库参考。"""


@functools.lru_cache(maxsize=1)
def _by_joint() -> dict[str, ActuatorGroup]:
    mapping: dict[str, ActuatorGroup] = {}
    for joint in JOINT_NAMES:
        groups = [g for g in ACTUATOR_GROUPS if g.matches(joint)]
        if not groups:
            raise ValueError(
                f"关节 {joint!r} 不属于任何执行器组 —— "
                f"请检查 config/actuators.yaml 的 patterns"
            )
        if len(groups) > 1:
            names = ", ".join(g.name for g in groups)
            raise ValueError(
                f"关节 {joint!r} 同时匹配多个执行器组（{names}）—— "
                f"patterns 存在重叠，请修正 config/actuators.yaml"
            )
        mapping[joint] = groups[0]
    return mapping


def get_actuator_group(joint_name: str) -> ActuatorGroup:
    """返回某关节所属的执行器组。"""
    try:
        return _by_joint()[joint_name]
    except KeyError:
        raise KeyError(
            f"未知关节：{joint_name!r}\n可用关节：{', '.join(JOINT_NAMES)}"
        ) from None


def get_gains(joint_name: str) -> tuple[float, float]:
    """返回关节的位置/速度增益 ``(stiffness, damping)``。"""
    g = get_actuator_group(joint_name)
    return (g.stiffness, g.damping)


def get_action_scale(joint_name: str) -> float:
    """返回关节的动作缩放系数。

    策略输出的动作值乘以本系数，得到目标位置增量（弧度）。
    """
    return get_actuator_group(joint_name).action_scale


# 正则模式 → action_scale，便于按模式批量取用
ACTION_SCALE: dict[str, float] = {
    pattern: g.action_scale for g in ACTUATOR_GROUPS for pattern in g.patterns
}

# 关节名 → action_scale，逐一展开，便于直接查表
ACTION_SCALE_BY_JOINT: dict[str, float] = {
    joint: get_action_scale(joint) for joint in JOINT_NAMES
}
