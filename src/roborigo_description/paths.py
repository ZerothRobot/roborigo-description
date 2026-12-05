"""资产与配置路径解析。

本模块集中处理 Roborigo 描述资产的路径，使消费方无需硬编码任何路径。
"""

from __future__ import annotations

import os
import re
from pathlib import Path

__all__ = [
    "PACKAGE_ROOT",
    "REPO_ROOT",
    "CONFIG_DIR",
    "ASSET_ROOT",
    "ROBOT_NAME",
    "ASSET_NAME",
    "asset_root",
    "config_dir",
    "get_config_path",
    "get_urdf_path",
    "get_mjcf_path",
    "get_mesh_dir",
    "get_usd_dir",
    "require_assets",
]

PACKAGE_ROOT: Path = Path(__file__).resolve().parent
REPO_ROOT: Path = PACKAGE_ROOT.parent.parent

# 机器人资产名。默认 roborigo；设置 ROBORIGO_ROBOT 可指向其他资产目录。
# 取值在导入时完成，消费方须在 import roborigo_description 之前设置环境变量。
ROBOT_NAME: str = os.environ.get("ROBORIGO_ROBOT", "roborigo")
if not re.fullmatch(r"[A-Za-z0-9_]+", ROBOT_NAME):
    raise ValueError(f"ROBORIGO_ROBOT 只允许字母、数字与下划线：{ROBOT_NAME!r}")

ASSET_NAME: str = ROBOT_NAME

# 配置目录：优先使用打包进 wheel 的副本，回退到仓库内的 config/
_PACKAGED_CONFIG = PACKAGE_ROOT / "config"
CONFIG_DIR: Path = _PACKAGED_CONFIG if _PACKAGED_CONFIG.is_dir() else REPO_ROOT / "config"

# 资产根目录。允许通过环境变量覆盖，便于消费方指向自定义位置。
ASSET_ROOT: Path = Path(os.environ.get("ROBORIGO_ASSET_ROOT", REPO_ROOT / "assets"))


def asset_root() -> Path:
    """返回机器人资产根目录。"""
    return ASSET_ROOT


def config_dir() -> Path:
    """返回配置目录（含 joints.yaml / actuators.yaml）。"""
    return CONFIG_DIR


def get_config_path(name: str) -> Path:
    """按文件名获取配置文件路径。

    优先返回机器人变体目录 ``config/<ROBOT_NAME>/<name>``，
    不存在时回退到共享配置 ``config/<name>``。
    例：``get_config_path("joints.yaml")``
    """
    override = CONFIG_DIR / ROBOT_NAME / name
    path = override if override.is_file() else CONFIG_DIR / name
    if not path.is_file():
        raise FileNotFoundError(
            f"配置文件不存在：{path}\n"
            f"（配置目录：{CONFIG_DIR}，机器人：{ROBOT_NAME}）"
        )
    return path


def get_urdf_path() -> Path:
    """返回 URDF 路径。"""
    return ASSET_ROOT / ASSET_NAME / "urdf" / f"{ASSET_NAME}.urdf"


def get_mjcf_path() -> Path:
    """返回 MJCF（MuJoCo XML）路径。

    MJCF 由消费方从权威 URDF 生成，本仓库不随资产提交该文件。
    """
    return ASSET_ROOT / ASSET_NAME / "mjcf" / f"{ASSET_NAME}.xml"


def get_mesh_dir() -> Path:
    """返回网格目录。"""
    return ASSET_ROOT / ASSET_NAME / "meshes"


def get_usd_dir() -> Path:
    """返回 USD 目录（Isaac Sim / Isaac Lab 使用）。"""
    return ASSET_ROOT / ASSET_NAME / "usd"


def require_assets() -> None:
    """校验资产是否已就位，未就位时抛出可操作的错误。

    资产未就位时，消费方调用本函数会得到明确指引，
    而不是一个难以理解的 ``FileNotFoundError``。
    """
    urdf = get_urdf_path()
    if not urdf.is_file():
        raise FileNotFoundError(
            f"Roborigo 机器人资产未就位：{urdf}\n"
            "\n"
            "可能的原因：\n"
            "  1. 资产未安装或未随仓库检出\n"
            "  2. 资产位于其他位置 —— 可设置环境变量 ROBORIGO_ASSET_ROOT 指向它\n"
            "\n"
            f"当前资产根目录：{ASSET_ROOT}"
        )
