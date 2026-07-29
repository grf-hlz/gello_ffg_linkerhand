"""Safety state machine for pausing and homing a follower robot arm."""

from __future__ import annotations

from enum import Enum
from typing import Any, Callable, Dict, Optional

import numpy as np

UR5_SAFE_HOME_JOINTS = np.array(
    [0.0, -1.57, 1.57, -1.57, -1.57, 0.0],
    dtype=np.float64,
)
DEFAULT_ARM_MAX_STEP_RAD = 0.015


class ArmControlMode(str, Enum):
    FOLLOWING = "following"
    PAUSED = "paused"
    RESETTING_TO_PAUSE = "resetting_to_pause"
    RESETTING_TO_FOLLOW = "resetting_to_follow"
    SYNCING_TO_LEADER = "syncing_to_leader"


class ArmSafetyController:
    """Apply pause/home transitions to the arm slice of a combined action.

    The hand portion of the action is never modified. A leader-button press
    toggles FOLLOWING -> PAUSED, then PAUSED -> RESETTING_TO_FOLLOW. Space
    always wins over the leader button and resets to home before staying paused.
    """

    def __init__(
        self,
        home_joints: np.ndarray = UR5_SAFE_HOME_JOINTS,
        max_step_rad: float = DEFAULT_ARM_MAX_STEP_RAD,
        completion_tolerance_rad: float = 1e-3,
        message_sink: Optional[Callable[[str], None]] = print,
    ) -> None:
        home = np.asarray(home_joints, dtype=np.float64).reshape(-1)
        if home.size == 0 or not np.isfinite(home).all():
            raise ValueError("home_joints 必须是非空有限向量")
        if max_step_rad <= 0:
            raise ValueError("max_step_rad 必须大于 0")
        if completion_tolerance_rad < 0:
            raise ValueError("completion_tolerance_rad 不能小于 0")

        self.home_joints = home.copy()
        self.arm_dofs = home.size
        self.max_step_rad = float(max_step_rad)
        self.completion_tolerance_rad = float(completion_tolerance_rad)
        self._message_sink = message_sink
        self._mode = ArmControlMode.FOLLOWING
        self._hold_target: Optional[np.ndarray] = None

    @property
    def mode(self) -> ArmControlMode:
        return self._mode

    def _message(self, text: str) -> None:
        if self._message_sink is not None:
            self._message_sink(text)

    def _pause_at(self, current_arm: np.ndarray) -> None:
        self._hold_target = current_arm.copy()
        self._mode = ArmControlMode.PAUSED
        self._message(
            "[UR5 安全控制] ⏸ 已暂停并保持当前位置；"
            "再次按 GELLO 夹爪将先回安全姿态，再恢复跟随。"
        )

    def _start_reset(self, resume_after_reset: bool) -> None:
        self._hold_target = self.home_joints.copy()
        self._mode = (
            ArmControlMode.RESETTING_TO_FOLLOW
            if resume_after_reset
            else ArmControlMode.RESETTING_TO_PAUSE
        )
        if resume_after_reset:
            self._message(
                "[UR5 安全控制] ↩ 正在回到安全姿态；"
                "到位后将限速衔接 GELLO 并恢复跟随。"
            )
        else:
            self._message(
                "[UR5 安全控制] ␣ 收到空格键："
                "正在回到安全姿态，到位后保持暂停。"
            )

    def _step_towards(
        self, current_arm: np.ndarray, target_arm: np.ndarray
    ) -> tuple[np.ndarray, bool]:
        delta = target_arm - current_arm
        reached = bool(np.max(np.abs(delta)) <= self.completion_tolerance_rad)
        if reached:
            return target_arm.copy(), True
        return (
            current_arm
            + np.clip(delta, -self.max_step_rad, self.max_step_rad),
            False,
        )

    def filter_action(
        self,
        obs: Dict[str, Any],
        requested_action: np.ndarray,
        *,
        toggle_pause_requested: bool = False,
        reset_requested: bool = False,
    ) -> np.ndarray:
        """Return an action whose arm portion obeys the safety state machine."""

        action = np.asarray(requested_action, dtype=np.float64).reshape(-1).copy()
        current = np.asarray(obs["joint_positions"], dtype=np.float64).reshape(-1)
        if action.size < self.arm_dofs or current.size < self.arm_dofs:
            raise ValueError(
                f"机械臂安全控制至少需要 {self.arm_dofs} 维状态/动作，"
                f"收到 state={current.size}, action={action.size}"
            )
        current_arm = current[: self.arm_dofs]
        requested_arm = action[: self.arm_dofs]
        if not np.isfinite(current_arm).all() or not np.isfinite(requested_arm).all():
            raise ValueError("机械臂状态或动作包含 NaN/Inf")

        # Space is an unconditional home-and-hold command and has priority.
        if reset_requested:
            self._start_reset(resume_after_reset=False)
        elif toggle_pause_requested:
            if self._mode == ArmControlMode.FOLLOWING:
                self._pause_at(current_arm)
            elif self._mode == ArmControlMode.PAUSED:
                self._start_reset(resume_after_reset=True)
            else:
                # A press during an automatic transition cancels motion at once.
                self._pause_at(current_arm)

        if self._mode == ArmControlMode.FOLLOWING:
            safe_arm = requested_arm
        elif self._mode == ArmControlMode.PAUSED:
            if self._hold_target is None:
                self._hold_target = current_arm.copy()
            safe_arm = self._hold_target
        elif self._mode in (
            ArmControlMode.RESETTING_TO_PAUSE,
            ArmControlMode.RESETTING_TO_FOLLOW,
        ):
            reset_mode = self._mode
            safe_arm, reached = self._step_towards(
                current_arm, self.home_joints
            )
            if reached:
                self._hold_target = self.home_joints.copy()
                if reset_mode == ArmControlMode.RESETTING_TO_FOLLOW:
                    self._mode = ArmControlMode.SYNCING_TO_LEADER
                    self._message(
                        "[UR5 安全控制] ✅ 已到安全姿态，"
                        "正在限速衔接 GELLO 当前姿态。"
                    )
                else:
                    self._mode = ArmControlMode.PAUSED
                    self._message(
                        "[UR5 安全控制] ✅ 已到安全姿态并保持暂停；"
                        "按 GELLO 夹爪可恢复跟随。"
                    )
        elif self._mode == ArmControlMode.SYNCING_TO_LEADER:
            safe_arm, reached = self._step_towards(current_arm, requested_arm)
            if reached:
                self._mode = ArmControlMode.FOLLOWING
                self._hold_target = None
                self._message("[UR5 安全控制] ▶ 已平滑恢复 GELLO 跟随。")
        else:  # pragma: no cover - Enum makes this unreachable
            raise RuntimeError(f"未知机械臂控制状态: {self._mode}")

        action[: self.arm_dofs] = safe_arm
        return action
