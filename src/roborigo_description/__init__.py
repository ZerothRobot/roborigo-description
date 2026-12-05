"""Roborigo 机器人描述。

本包提供 Roborigo 人形机器人的关节定义、执行器参数与仿真资产路径。
``roborigo-retarget``、``roborigo-rl-mjlab``、``roborigo-rl-isaaclab``、``roborigo-deploy``
全部从本包消费机器人描述。

快速上手::

    from roborigo_description import JOINT_NAMES, get_joint_limits, get_action_scale

    print(len(JOINT_NAMES))                        # 21
    print(get_joint_limits("left_knee_joint"))     # (0.0, 1.2217)
    print(get_action_scale("left_knee_joint"))     # 0.125
"""

from __future__ import annotations

from .actuators import (
    ACTION_SCALE,
    ACTION_SCALE_BY_JOINT,
    ACTUATOR_GROUPS,
    VELOCITY_LIMIT_BY_JOINT,
    EFFORT_LIMIT_BY_JOINT,
    SIM_EFFORT_LIMIT_BY_JOINT,
    MOTOR_MODEL_BY_JOINT,
    HARDWARE_NOTES,
    MOTOR_SPECS,
    ActuatorGroup,
    get_action_scale,
    get_actuator_group,
    get_gains,
    get_velocity_limit,
    get_effort_limit,
    get_sim_effort_limit,
    get_motor_model,
)
from .imu import (
    IMU,
    IMU_ACCELEROMETER_SENSOR,
    IMU_GYRO_SENSOR,
    IMU_QUATERNION_SENSOR,
    IMU_MOUNT_POS,
    IMU_MOUNT_QUAT_WXYZ,
    IMU_PARENT_LINK,
    IMU_SITE_NAME,
    IMU_UPDATE_RATE_HZ,
    IMU_VELOCIMETER_SENSOR,
    ImuDef,
    get_imu,
)
from .joints import (
    COLLISION_CFG,
    INITIAL_BASE_POSITION,
    INITIAL_JOINT_POSITIONS,
    JOINT_INDEX,
    JOINT_NAMES,
    JOINTS,
    NUM_JOINTS,
    SOFT_JOINT_POS_LIMIT_FACTOR,
    ROOT_STAND_HEIGHT,
    JointDef,
    get_joint,
    get_joint_axis,
    get_joint_limits,
    joint_index,
    limb_joints,
)
from .paths import (
    ASSET_NAME,
    ASSET_ROOT,
    CONFIG_DIR,
    PACKAGE_ROOT,
    REPO_ROOT,
    ROBOT_NAME,
    asset_root,
    config_dir,
    get_config_path,
    get_mesh_dir,
    get_mjcf_path,
    get_urdf_path,
    get_usd_dir,
    require_assets,
)

__version__ = "0.2.0"

__all__ = [
    "__version__",
    # 关节
    "JointDef",
    "JOINTS",
    "JOINT_NAMES",
    "JOINT_INDEX",
    "NUM_JOINTS",
    "get_joint",
    "get_joint_limits",
    "get_joint_axis",
    "joint_index",
    "limb_joints",
    "INITIAL_BASE_POSITION",
    "INITIAL_JOINT_POSITIONS",
    "COLLISION_CFG",
    "SOFT_JOINT_POS_LIMIT_FACTOR",
    "ROOT_STAND_HEIGHT",
    # IMU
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
    # 执行器
    "ActuatorGroup",
    "ACTUATOR_GROUPS",
    "ACTION_SCALE",
    "ACTION_SCALE_BY_JOINT",
    "VELOCITY_LIMIT_BY_JOINT",
    "EFFORT_LIMIT_BY_JOINT",
    "SIM_EFFORT_LIMIT_BY_JOINT",
    "MOTOR_MODEL_BY_JOINT",
    "get_velocity_limit",
    "get_effort_limit",
    "get_sim_effort_limit",
    "get_motor_model",
    "HARDWARE_NOTES",
    "MOTOR_SPECS",
    "get_actuator_group",
    "get_gains",
    "get_action_scale",
    # 路径
    "PACKAGE_ROOT",
    "REPO_ROOT",
    "CONFIG_DIR",
    "ASSET_ROOT",
    "ASSET_NAME",
    "ROBOT_NAME",
    "asset_root",
    "config_dir",
    "get_config_path",
    "get_urdf_path",
    "get_mjcf_path",
    "get_mesh_dir",
    "get_usd_dir",
    "require_assets",
    # 便捷函数
    "get_mjcf_spec",
]


def get_mjcf_spec():
    """加载 MJCF 并注入网格，返回 ``mujoco.MjSpec``。

    需要机器人资产已就位（见 ``require_assets``）。未就位时抛出带指引的错误。

    例::

        spec = get_mjcf_spec()
        model = spec.compile()
    """
    import mujoco

    require_assets()
    spec = mujoco.MjSpec.from_file(str(get_mjcf_path()))

    assets: dict[str, bytes] = {}
    mesh_dir = get_mesh_dir()
    if mesh_dir.is_dir():
        for path in mesh_dir.rglob("*"):
            if path.is_file():
                assets[path.name] = path.read_bytes()
    spec.assets = assets
    return spec
