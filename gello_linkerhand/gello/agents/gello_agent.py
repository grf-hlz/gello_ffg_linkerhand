import os
import time
from dataclasses import dataclass
from typing import Dict, Optional, Sequence, Tuple

import numpy as np

from gello.agents.agent import Agent
from gello.robots.dynamixel import DynamixelRobot


@dataclass
class DynamixelRobotConfig:
    joint_ids: Sequence[int]
    """The joint ids of GELLO (not including the gripper). Usually (1, 2, 3 ...)."""

    joint_offsets: Sequence[float]
    """The joint offsets of GELLO. There needs to be a joint offset for each joint_id and should be a multiple of pi/2."""

    joint_signs: Sequence[int]
    """The joint signs of GELLO. There needs to be a joint sign for each joint_id and should be either 1 or -1.

    This will be different for each arm design. Refernce the examples below for the correct signs for your robot.
    """

    gripper_config: Optional[Tuple[int, int, int]]
    """Optional tuple of gripper ID, open degrees and closed degrees."""

    def __post_init__(self):
        assert len(self.joint_ids) == len(self.joint_offsets)
        assert len(self.joint_ids) == len(self.joint_signs)

    def make_robot(
        self,
        port: str = "/dev/ttyUSB0",
        start_joints: Optional[np.ndarray] = None,
        gripper_read_optional: bool = False,
    ) -> DynamixelRobot:
        return DynamixelRobot(
            joint_ids=self.joint_ids,
            joint_offsets=list(self.joint_offsets),
            real=True,
            joint_signs=list(self.joint_signs),
            port=port,
            gripper_config=self.gripper_config,
            gripper_read_optional=gripper_read_optional,
            start_joints=start_joints,
        )


PORT_CONFIG_MAP: Dict[str, DynamixelRobotConfig] = {
    # xArm
    "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FT3M9NVB-if00-port0": DynamixelRobotConfig(
        joint_ids=(1, 2, 3, 4, 5, 6, 7),
        joint_offsets=(
            3 * np.pi / 2,
            2 * np.pi / 2,
            1 * np.pi / 2,
            4 * np.pi / 2,
            -2 * np.pi / 2 + 2 * np.pi,
            3 * np.pi / 2,
            4 * np.pi / 2,
        ),
        joint_signs=(1, -1, 1, 1, 1, -1, 1),
        gripper_config=(8, 195, 152),
    ),
    # yam
    "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTA2U4GA-if00-port0": DynamixelRobotConfig(
        joint_ids=(1, 2, 3, 4, 5, 6),
        joint_offsets=[
            0 * np.pi,
            2 * np.pi / 2,
            4 * np.pi / 2,
            6 * np.pi / 6,
            5 * np.pi / 3,
            2 * np.pi / 2,
        ],
        joint_signs=(1, -1, -1, -1, 1, 1),
        gripper_config=(
            7,
            -30,
            24,
        ),  # Reversed: now starts open (-30) and closes on press (24)
    ),
    # Left UR
    "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAOEW7T-if00-port0": DynamixelRobotConfig(
        joint_ids=(1, 2, 3, 4, 5, 6),
        joint_offsets=(
            1*np.pi/2,
            3*np.pi/2,
            2*np.pi/2,
            2*np.pi/2,
            2*np.pi/2,
            2*np.pi/2,
        ),
        joint_signs=(1, 1, -1, 1, 1, 1),
        gripper_config=(7, 201, 160),
    ),
    # Right UR
    "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FT7WBG6A-if00-port0": DynamixelRobotConfig(
        joint_ids=(1, 2, 3, 4, 5, 6),
        joint_offsets=(
            np.pi + 0 * np.pi,
            2 * np.pi + np.pi / 2,
            2 * np.pi + np.pi / 2,
            2 * np.pi + np.pi / 2,
            1 * np.pi,
            3 * np.pi / 2,
        ),
        joint_signs=(1, 1, -1, 1, 1, 1),
        gripper_config=(7, 286, 248),
    ),
}


class GelloAgent(Agent):
    def __init__(
        self,
        port: str,
        dynamixel_config: Optional[DynamixelRobotConfig] = None,
        start_joints: Optional[np.ndarray] = None,
        gripper_read_optional: bool = False,
    ):
        # Ensure start_joints is a numpy array if provided
        if start_joints is not None and not isinstance(start_joints, np.ndarray):
            start_joints = np.array(start_joints)
        if dynamixel_config is not None:
            self._robot = dynamixel_config.make_robot(
                port=port,
                start_joints=start_joints,
                gripper_read_optional=gripper_read_optional,
            )
        else:
            assert os.path.exists(port), port
            assert port in PORT_CONFIG_MAP, f"Port {port} not in config map"

            config = PORT_CONFIG_MAP[port]
            self._robot = config.make_robot(
                port=port,
                start_joints=start_joints,
                gripper_read_optional=gripper_read_optional,
            )

    def act(self, obs: Dict[str, np.ndarray]) -> np.ndarray:
        return self._robot.get_joint_state()

    @property
    def gripper_sample_initialized(self) -> bool:
        return self._robot.gripper_sample_initialized

    def close(self) -> None:
        self._robot.close()


class GelloArmButtonAgent(Agent):
    """Expose six arm joints while turning the GELLO gripper into a button."""

    def __init__(
        self,
        agent: Agent,
        arm_dofs: int = 6,
        press_threshold: float = 0.65,
        release_threshold: float = 0.35,
        debounce_sec: float = 0.25,
    ) -> None:
        if arm_dofs <= 0:
            raise ValueError("arm_dofs 必须大于 0")
        if not 0 <= release_threshold < press_threshold <= 1:
            raise ValueError(
                "夹爪阈值必须满足 0 <= release_threshold < press_threshold <= 1"
            )
        if debounce_sec < 0:
            raise ValueError("debounce_sec 不能小于 0")

        self._agent = agent
        self._arm_dofs = int(arm_dofs)
        self._press_threshold = float(press_threshold)
        self._release_threshold = float(release_threshold)
        self._debounce_sec = float(debounce_sec)
        self._button_down: Optional[bool] = None
        self._press_pending = False
        self._last_press_monotonic = float("-inf")
        self._gripper_position = 0.0

    @property
    def gripper_position(self) -> float:
        return self._gripper_position

    def act(self, obs: Dict[str, np.ndarray]) -> np.ndarray:
        state = np.asarray(self._agent.act(obs), dtype=np.float64).reshape(-1)
        expected = self._arm_dofs + 1
        if state.shape != (expected,):
            raise ValueError(
                f"GELLO arm+gripper 期望 {expected} 维，收到 {state.shape[0]} 维"
            )

        # The optional gripper channel may be unavailable for the first few
        # arm samples. Do not treat its temporary fallback value as a physical
        # button state; the first real gripper sample only initializes state.
        gripper_sample_initialized = bool(
            getattr(self._agent, "gripper_sample_initialized", True)
        )
        if not gripper_sample_initialized:
            return state[: self._arm_dofs].copy()

        gripper = float(state[-1])
        if not np.isfinite(gripper) or not 0 <= gripper <= 1:
            raise ValueError(f"GELLO 夹爪归一化位置越界: {gripper}")
        self._gripper_position = gripper

        # The first sample only establishes the physical button state. This
        # prevents startup with an already-closed gripper from pausing the UR5.
        if self._button_down is None:
            self._button_down = gripper >= self._press_threshold
        elif not self._button_down and gripper >= self._press_threshold:
            self._button_down = True
            now = time.monotonic()
            if now - self._last_press_monotonic >= self._debounce_sec:
                self._press_pending = True
                self._last_press_monotonic = now
        elif self._button_down and gripper <= self._release_threshold:
            self._button_down = False

        return state[: self._arm_dofs].copy()

    def consume_gripper_press(self) -> bool:
        pressed = self._press_pending
        self._press_pending = False
        return pressed

    def close(self) -> None:
        close = getattr(self._agent, "close", None)
        if close is not None:
            close()
