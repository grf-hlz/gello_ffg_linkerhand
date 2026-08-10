"""UR5-CB3 arm plus ROS 2 controlled Linker Hand O6 follower.

把"机械臂(6 关节弧度)"与"灵巧手(6 关节电机值 0~255)"组合成一个 12 维的
``Robot``，挂到 gello 的 ``RobotEnv`` / ZMQ 节点上。

动作 / 状态向量布局（12 维）::

    index 0..5   -> UR5 六个关节角(弧度)
    index 6..11  -> Linker Hand O6 六个关节电机值(0~255)

观测字典在 UR 原有字段基础上扩展::

    joint_positions   (12,)  机械臂6 + 灵巧手6
    joint_velocities  (12,)  机械臂6 + 灵巧手6（实际反馈）
    ee_pos_quat       (7,)   UR TCP 占位(保持与原框架一致)
    hand_touch        (5,10,4)  get_matrix_touch 五指原始压力矩阵

The UR side stays in the Conda process and uses ``ur_rtde``.  The hand wrapper
only talks to the ROS 2 bridge; ``ros2_hand_ws`` is the sole CAN owner.
"""

from typing import Dict

import numpy as np

from gello.hand_io import (
    DEFAULT_BRIDGE_HOST,
    DEFAULT_HAND_COMMAND_PORT,
    DEFAULT_HAND_TELEMETRY_PORT,
    O6_NUM_DOFS,
)
from gello.robots.linker_hand import LinkerHandRobot
from gello.robots.robot import Robot

UR_NUM_DOFS = 6


class URWithHandRobot(Robot):
    """UR5-CB3 + Linker Hand O6 组合 follower。"""

    def __init__(
        self,
        robot_ip: str = "192.168.1.10",
        hand_bridge_host: str = DEFAULT_BRIDGE_HOST,
        hand_telemetry_port: int = DEFAULT_HAND_TELEMETRY_PORT,
        hand_command_port: int = DEFAULT_HAND_COMMAND_PORT,
        hand_control_hz: float = 30.0,
        hand_state_timeout: float = 1.0,
        collect_touch: bool = True,
        mock: bool = False,
    ):
        self._mock = mock
        # 机械臂：夹爪已物理拆除，no_gripper=True -> URRobot 输出/接收 6 维
        if mock:
            from gello.robots.robot import PrintRobot

            print("[URWithHandRobot] ⚠️ mock 模式：UR 用 PrintRobot 占位")
            self._ur = PrintRobot(UR_NUM_DOFS, dont_print=True)
        else:
            from gello.robots.ur import URRobot

            self._ur = URRobot(robot_ip=robot_ip, no_gripper=True)

        # 灵巧手
        self._hand = LinkerHandRobot(
            bridge_host=hand_bridge_host,
            telemetry_port=hand_telemetry_port,
            command_port=hand_command_port,
            control_hz=hand_control_hz,
            state_timeout=hand_state_timeout,
            collect_touch=collect_touch,
            mock=mock,
        )

    # ------------------------------------------------------------------ #
    # Robot 协议
    # ------------------------------------------------------------------ #
    def num_dofs(self) -> int:
        return UR_NUM_DOFS + O6_NUM_DOFS  # 12

    def get_joint_state(self) -> np.ndarray:
        ur = np.asarray(self._ur.get_joint_state(), dtype=np.float64).reshape(-1)[:UR_NUM_DOFS]
        hand = self._hand.get_joint_state()
        return np.concatenate([ur, hand])

    def command_joint_state(self, joint_state: np.ndarray) -> None:
        js = np.asarray(joint_state, dtype=np.float64).reshape(-1)
        if js.shape != (self.num_dofs(),):
            raise ValueError(
                f"期望 {self.num_dofs()} 维 (UR{UR_NUM_DOFS}+O6{O6_NUM_DOFS}), "
                f"收到 {js.shape[0]}"
            )
        # UR：高频伺服（阻塞到自身周期）
        self._ur.command_joint_state(js[:UR_NUM_DOFS])
        # 灵巧手：非阻塞写目标缓存
        self._hand.command_joint_state(js[UR_NUM_DOFS:])

    def move_arm_to_joint_state(
        self,
        joint_state: np.ndarray,
        speed_rad_s: float = 0.5,
        acceleration_rad_s2: float = 1.0,
    ) -> np.ndarray:
        """Move only the UR arm before teleoperation; leave O6 untouched."""

        target = np.asarray(joint_state, dtype=np.float64).reshape(-1)
        if target.shape != (UR_NUM_DOFS,):
            raise ValueError(
                f"UR5 启动回位期望 {UR_NUM_DOFS} 维目标，收到 {target.shape}"
            )
        move_arm = getattr(self._ur, "move_to_joint_state", None)
        if callable(move_arm):
            return np.asarray(
                move_arm(
                    target,
                    speed_rad_s=speed_rad_s,
                    acceleration_rad_s2=acceleration_rad_s2,
                ),
                dtype=np.float64,
            )

        # Keep the server's --mock mode useful even though PrintRobot does not
        # implement the optional blocking-move extension.
        if self._mock:
            self._ur.command_joint_state(target)
            return np.asarray(self._ur.get_joint_state(), dtype=np.float64)
        raise RuntimeError("当前 UR follower 不支持启动 moveJ")

    def get_observations(self) -> Dict[str, np.ndarray]:
        ur_obs = self._ur.get_observations()
        ur_joints = np.asarray(ur_obs["joint_positions"], dtype=np.float64).reshape(-1)[
            :UR_NUM_DOFS
        ]
        ur_velocities = np.asarray(
            ur_obs.get("joint_velocities", np.zeros(UR_NUM_DOFS)), dtype=np.float64
        ).reshape(-1)[:UR_NUM_DOFS]
        hand_obs = self._hand.get_observations()
        hand_joints = hand_obs["hand_joint_positions"]
        hand_velocities = hand_obs["hand_joint_velocities"]
        hand_touch = hand_obs["hand_touch"]

        joint_positions = np.concatenate([ur_joints, hand_joints])
        joint_velocities = np.concatenate([ur_velocities, hand_velocities])
        ee_pos_quat = np.asarray(ur_obs.get("ee_pos_quat", np.zeros(7)))

        return {
            "joint_positions": joint_positions,
            "joint_velocities": joint_velocities,
            "ee_pos_quat": ee_pos_quat,
            "hand_touch": hand_touch,
            # 兼容字段：原框架部分代码期望存在 gripper_position；这里给标量 0 占位
            "gripper_position": np.zeros(1),
            "hand_bridge_ready": hand_obs["hand_bridge_ready"],
            "hand_touch_ready": hand_obs["hand_touch_ready"],
            "hand_state_age": hand_obs["hand_state_age"],
            "hand_touch_age": hand_obs["hand_touch_age"],
            "hand_touch_source": hand_obs["hand_touch_source"],
        }

    def close(self) -> None:
        close_ur = getattr(self._ur, "close", None)
        if close_ur is not None:
            close_ur()
        self._hand.close()


def main():
    robot = URWithHandRobot(mock=True)
    print("num_dofs:", robot.num_dofs())
    cmd = np.zeros(12)
    cmd[6:] = 255
    robot.command_joint_state(cmd)
    obs = robot.get_observations()
    for k, v in obs.items():
        print(k, np.asarray(v).shape)
    robot.close()


if __name__ == "__main__":
    main()
