"""Shared utilities for robot control loops."""

import datetime
import time
from pathlib import Path
from typing import Any, Dict, Optional

import numpy as np
import torch

from gello.agents.agent import Agent
from gello.env import RobotEnv
from gello.hand_io import O6_JOINT_NAMES, O6_NUM_DOFS, TOUCH_NAMES, TOUCH_SHAPE

DEFAULT_MAX_JOINT_DELTA = 1.0


def move_to_start_position(
    env: RobotEnv, agent: Agent, max_delta: float = 1.0, steps: int = 25
) -> bool:
    """Move robot to start position gradually.

    Args:
        env: Robot environment
        agent: Agent that provides target position
        max_delta: Maximum joint delta per step
        steps: Number of steps for gradual movement

    Returns:
        bool: True if successful, False if position too far
    """
    print("Going to start position")
    start_pos = agent.act(env.get_obs())
    obs = env.get_obs()
    joints = obs["joint_positions"]

    abs_deltas = np.abs(start_pos - joints)
    id_max_joint_delta = np.argmax(abs_deltas)

    max_joint_delta = DEFAULT_MAX_JOINT_DELTA
    if abs_deltas[id_max_joint_delta] > max_joint_delta:
        id_mask = abs_deltas > max_joint_delta
        print()
        ids = np.arange(len(id_mask))[id_mask]
        for i, delta, joint, current_j in zip(
            ids,
            abs_deltas[id_mask],
            start_pos[id_mask],
            joints[id_mask],
        ):
            print(
                f"joint[{i}]: \t delta: {delta:4.3f} , leader: \t{joint:4.3f} , follower: \t{current_j:4.3f}"
            )
        return False

    print(f"Start pos: {len(start_pos)}", f"Joints: {len(joints)}")
    assert len(start_pos) == len(
        joints
    ), f"agent output dim = {len(start_pos)}, but env dim = {len(joints)}"

    for _ in range(steps):
        obs = env.get_obs()
        command_joints = agent.act(obs)
        current_joints = obs["joint_positions"]
        delta = command_joints - current_joints
        max_joint_delta = np.abs(delta).max()
        if max_joint_delta > max_delta:
            delta = delta / max_joint_delta * max_delta
        env.step(current_joints + delta)

    return True


class SaveInterface:
    """Handles keyboard-based data saving interface."""

    def __init__(
        self,
        data_dir: str = "data",
        agent_name: str = "Agent",
        expand_user: bool = False,
    ):
        """Initialize save interface.

        Args:
            data_dir: Base directory for saving data
            agent_name: Name of agent (used for subdirectory)
            expand_user: Whether to expand ~ in data_dir path
        """
        from gello.data_utils.keyboard_interface import KBReset

        self.kb_interface = KBReset()
        self.data_dir = Path(data_dir).expanduser() if expand_user else Path(data_dir)
        self.agent_name = agent_name
        self.save_path: Optional[Path] = None

        print("Save interface enabled. Use keyboard controls:")
        print("  S: Start recording")
        print("  Q: Stop recording")

    def update(self, obs: Dict[str, Any], action: np.ndarray) -> Optional[str]:
        """Update save interface and handle saving.

        Args:
            obs: Current observations
            action: Current action

        Returns:
            Optional[str]: "quit" if user wants to exit, None otherwise
        """
        from gello.data_utils.format_obs import save_frame

        dt = datetime.datetime.now()
        state = self.kb_interface.update()

        if state == "start":
            dt_time = datetime.datetime.now()
            self.save_path = (
                self.data_dir / self.agent_name / dt_time.strftime("%m%d_%H%M%S")
            )
            self.save_path.mkdir(parents=True, exist_ok=True)
            print(f"Saving to {self.save_path}")
        elif state == "save":
            if self.save_path is not None:
                save_frame(self.save_path, dt, obs, action)
        elif state == "normal":
            self.save_path = None
        elif state == "quit":
            print("\nExiting.")
            return "quit"
        else:
            raise ValueError(f"Invalid state {state}")

        return None

# === 维度约定（与 URWithHandRobot / CombinedArmHandAgent 严格一致）===
# observation.state / action 共 12 维：
#   [0:6]  UR5-CB3 六关节角(弧度)
#   [6:12] Linker Hand O6 六关节电机值(0~255)
# observation.touch 为 O6 五指原始矩阵触觉：
#   shape=(5,10,4)，finger 顺序为 thumb/index/middle/ring/little
ARM_JOINT_NAMES = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow",
    "wrist_1",
    "wrist_2",
    "wrist_3",
]
HAND_JOINT_NAMES = list(O6_JOINT_NAMES)
STATE_NAMES = ARM_JOINT_NAMES + HAND_JOINT_NAMES
STATE_DIM = len(STATE_NAMES)
IMAGE_SHAPE = (480, 640, 3)


def build_lerobot_features(collect_touch: bool = True) -> Dict[str, Dict[str, Any]]:
    """Return the single source of truth for the LeRobot v3 recording schema."""

    image_dim_names = ["height", "width", "channel"]
    features: Dict[str, Dict[str, Any]] = {
        "observation.state": {
            "dtype": "float32",
            "shape": (STATE_DIM,),
            "names": STATE_NAMES,
        },
        "action": {
            "dtype": "float32",
            "shape": (STATE_DIM,),
            "names": STATE_NAMES,
        },
        "observation.images.base": {
            "dtype": "video",
            "shape": IMAGE_SHAPE,
            "names": image_dim_names,
        },
        "observation.images.wrist": {
            "dtype": "video",
            "shape": IMAGE_SHAPE,
            "names": image_dim_names,
        },
    }
    if collect_touch:
        features["observation.touch"] = {
            "dtype": "float32",
            "shape": TOUCH_SHAPE,
            "names": list(TOUCH_NAMES),
        }
    return features


class LeRobotSaveInterface:
    """lerobotv3.0 数据采集接口（UR5 + Linker Hand O6 融合版）。

    相对原夹爪版本的变化：
    - observation.state / action 由 7 维(6臂+1夹爪) 升为 12 维(6臂+6灵巧手关节)。
    - observation.touch 记录 O6 ``get_matrix_touch`` 原始五指矩阵，
      shape=(5,10,4)，finger 顺序为 thumb/index/middle/ring/little。
    - 如需完全不记录触觉，使用 ``--no-touch`` 和独立 repo_id。
    - 因格式变更，默认 repo_id 改为新数据集名，避免与旧 7 维数据集混用导致维度冲突。
    """

    def __init__(
        self,
        repo_id: str = "local/ur5_linkerhand_matrix_touch_dataset",
        fps: int = 30,
        task_name: str = "UR5 + LinkerHand O6 Teleoperation Task",
        collect_touch: bool = True,
    ):
        from gello.data_utils.keyboard_interface import KBReset
        from lerobot.datasets.lerobot_dataset import HF_LEROBOT_HOME, LeRobotDataset

        if fps <= 0:
            raise ValueError("LeRobot fps 必须大于 0")

        self.kb_interface = KBReset()
        self.is_recording = False
        self.task_name = task_name
        self.collect_touch = collect_touch
        self.fps = int(fps)
        self._frame_period = 1.0 / self.fps
        self._next_frame_monotonic: Optional[float] = None

        # 只定义业务字段。timestamp / frame_index / episode_index / task_index
        # 属于 LeRobot 的 DEFAULT_FEATURES，由框架自动管理，不需要也不能在此覆盖。
        features = build_lerobot_features(self.collect_touch)
        self.expected_features = features

        dataset_path = Path(HF_LEROBOT_HOME) / repo_id
        if dataset_path.exists():
            print(f"\n[LeRobot] 📂 发现已有数据集，开启【追加模式】 ({repo_id})")
            self.dataset = LeRobotDataset(repo_id)
            self._validate_existing_dataset()
        else:
            print(f"\n[LeRobot] ✨ 创建【全新】数据集 ({repo_id})")
            self.dataset = LeRobotDataset.create(
                repo_id=repo_id,
                fps=fps,
                features=features,
                robot_type="ur5_linkerhand_o6",
            )

        print("操作指南: \n  按 [S] 键开始录制一个 Episode \n  按 [Q] 键停止录制（回到待机）\n  按 [Esc] 键退出程序（若正在录制则先自动保存）")

    def _validate_existing_dataset(self) -> None:
        """Refuse to append frames to a dataset with a different v3 schema."""

        if int(self.dataset.fps) != self.fps:
            raise ValueError(
                f"已有数据集 fps={self.dataset.fps}，本次请求 fps={self.fps}；"
                "请更换 repo_id，禁止混写。"
            )
        actual_features = self.dataset.meta.features
        actual_has_touch = "observation.touch" in actual_features
        if actual_has_touch != self.collect_touch:
            raise ValueError(
                "已有数据集的 observation.touch 配置与本次 collect_touch 不一致；"
                "请更换 repo_id，禁止混写。"
            )
        for key, expected in self.expected_features.items():
            if key not in actual_features:
                raise ValueError(f"已有数据集缺少字段 {key}；请更换 repo_id")
            actual = actual_features[key]
            if actual.get("dtype") != expected["dtype"]:
                raise ValueError(
                    f"已有数据集 {key}.dtype={actual.get('dtype')}，"
                    f"期望 {expected['dtype']}"
                )
            if tuple(actual.get("shape", ())) != tuple(expected["shape"]):
                raise ValueError(
                    f"已有数据集 {key}.shape={actual.get('shape')}，"
                    f"期望 {expected['shape']}"
                )
            if actual.get("names") != expected.get("names"):
                raise ValueError(
                    f"已有数据集 {key}.names={actual.get('names')}，"
                    f"期望 {expected.get('names')}"
                )

    @staticmethod
    def _fixed_vector(values: Any, length: int, label: str) -> np.ndarray:
        array = np.asarray(values, dtype=np.float32).reshape(-1)
        if array.shape != (length,):
            raise ValueError(f"{label} 期望 shape=({length},)，收到 {array.shape}")
        if not np.isfinite(array).all():
            raise ValueError(f"{label} 包含 NaN 或 Inf")
        return array

    @staticmethod
    def _fixed_array(values: Any, shape: tuple[int, ...], label: str) -> np.ndarray:
        array = np.asarray(values, dtype=np.float32)
        if array.shape != shape:
            raise ValueError(f"{label} 期望 shape={shape}，收到 {array.shape}")
        if not np.isfinite(array).all():
            raise ValueError(f"{label} 包含 NaN 或 Inf")
        return np.ascontiguousarray(array)

    def _process_image(self, img_array: np.ndarray, label: str) -> torch.Tensor:
        img_array = np.asarray(img_array)
        if img_array.shape != IMAGE_SHAPE:
            raise ValueError(f"{label} 期望 shape={IMAGE_SHAPE}，收到 {img_array.shape}")
        # 视频编码器只接受 uint8 HWC 格式
        if img_array.dtype != np.uint8:
            if not np.isfinite(img_array).all():
                raise ValueError(f"{label} 包含 NaN 或 Inf")
            if img_array.dtype in [np.float32, np.float64] and img_array.max() <= 1.0:
                # clip 防止浮点精度导致的轻微越界（如 1.0001）在 astype 时溢出回绕
                img_array = img_array * 255.0
            img_array = np.clip(img_array, 0, 255).astype(np.uint8)

        # FFmpeg 要求内存连续，np.ascontiguousarray 保证这一点
        return torch.from_numpy(np.ascontiguousarray(img_array))

    def _add_frame(self, obs: Dict[str, Any], action: np.ndarray) -> None:
        """组装并写入一帧（start 与 save 共用，避免重复且保证维度一致）。"""
        state = self._fixed_vector(obs["joint_positions"], STATE_DIM, "observation.state")
        action = self._fixed_vector(action, STATE_DIM, "action")
        hand_state = state[-O6_NUM_DOFS:]
        hand_action = action[-O6_NUM_DOFS:]
        if np.any((hand_state < 0) | (hand_state > 255)):
            raise ValueError(f"observation.state 的 O6 部分越界: {hand_state}")
        if np.any((hand_action < 0) | (hand_action > 255)):
            raise ValueError(f"action 的 O6 部分越界: {hand_action}")

        frame = {
            "observation.state": torch.from_numpy(state),
            "action": torch.from_numpy(action),
            "observation.images.wrist": self._process_image(
                obs["wrist_rgb"], "observation.images.wrist"
            ),
            "observation.images.base": self._process_image(
                obs["base_rgb"], "observation.images.base"
            ),
            "task": self.task_name,
        }
        if self.collect_touch:
            touch = self._fixed_array(
                obs.get("hand_touch", np.zeros(TOUCH_SHAPE, dtype=np.float32)),
                TOUCH_SHAPE,
                "observation.touch",
            )
            if np.any((touch < 0) | (touch > 255)):
                raise ValueError(f"observation.touch 越界: {touch}")
            frame["observation.touch"] = torch.from_numpy(touch)
        self.dataset.add_frame(frame)

    @staticmethod
    def _hand_state_ready(obs: Dict[str, Any]) -> bool:
        value = np.asarray(obs.get("hand_bridge_ready", [1.0])).reshape(-1)
        return bool(value.size and np.isfinite(value[0]) and value[0] > 0.5)

    @staticmethod
    def _touch_ready(obs: Dict[str, Any]) -> bool:
        value = np.asarray(obs.get("hand_touch_ready", [1.0])).reshape(-1)
        return bool(value.size and np.isfinite(value[0]) and value[0] > 0.5)

    def _recording_inputs_ready(self, obs: Dict[str, Any]) -> tuple[bool, str]:
        if not self._hand_state_ready(obs):
            return False, "O6 实际状态"
        if self.collect_touch and not self._touch_ready(obs):
            return False, "O6 matrix_touch 触觉"
        return True, ""

    def _abort_invalid_episode(self, missing: str) -> None:
        print(
            f"[LeRobot] {missing}中断；丢弃当前未完成 Episode，"
            "禁止写入陈旧或占位数据。"
        )
        self.dataset.clear_episode_buffer()
        self.is_recording = False
        self._next_frame_monotonic = None

    def update(self, obs: Dict[str, Any], action: np.ndarray) -> Optional[str]:
        # 每帧调用一次，轮询键盘状态，驱动录制状态机。
        # 状态机流转：
        #   待机(normal) --[S键]--> 录制中(start→save) --[Q键]--> 待机(normal)
        #                                                --[Esc键]--> 退出(quit)
        state = self.kb_interface.update()

        inputs_ready, missing_input = self._recording_inputs_ready(obs)
        if self.is_recording and not inputs_ready:
            self._abort_invalid_episode(missing_input)
            return None

        if state == "start":
            # S 键按下时触发一次。立即写入第一帧，再设置录制标志。
            # 注意：KBReset 只在按键帧返回 "start"，下一帧起持续返回 "save"，
            # 若不在此写帧，每个 Episode 的第一帧会永远丢失。
            if not self.is_recording:
                if not inputs_ready:
                    print(f"[LeRobot] {missing_input}未就绪，拒绝开始录制。")
                    return None
                current_count = self.dataset.num_episodes + 1
                print(f"\n[LeRobot] 🎥 开始录制第 【{current_count}】 条 Episode...")
                self.is_recording = True
                self._add_frame(obs, action)
                self._next_frame_monotonic = time.monotonic() + self._frame_period

        elif state == "save":
            # 录制进行中，每帧持续写入。add_frame 仅缓存到内存，不落盘，
            # 视频帧写入临时目录，需等 save_episode() 才完成编码。
            now = time.monotonic()
            if (
                self.is_recording
                and self._next_frame_monotonic is not None
                and now >= self._next_frame_monotonic
            ):
                self._add_frame(obs, action)
                # Advance on the ideal fps grid instead of resetting to `now`.
                # This avoids turning 30 fps into 25 fps in a 100 Hz loop.
                while self._next_frame_monotonic <= now:
                    self._next_frame_monotonic += self._frame_period

        elif state == "normal" and self.is_recording:
            # Q 键按下时触发。将本 Episode 的缓存数据编码落盘（视频编码在此阶段完成，
            # 可能耗时数秒），然后重置录制标志回到待机。
            print("[LeRobot] ⏹️ 保存当前 Episode (编码视频中)...")
            self.dataset.save_episode()
            self.is_recording = False
            self._next_frame_monotonic = None
            # 视频保存完后，再报一次平安
            print(f"[LeRobot] ✅ 保存成功！当前数据集总共包含 【{self.dataset.num_episodes}】 条轨迹。")

        elif state == "quit":
            # Esc 键按下时触发。若正在录制则先保存当前 Episode，再通知控制循环退出。
            if self.is_recording:
                print("[LeRobot] ⏹️ 保存当前 Episode (编码视频中)...")
                self.dataset.save_episode()
            print("[LeRobot] ✅ 退出程序。")
            return "quit"

        return None


def run_control_loop(
    env: RobotEnv,
    agent: Agent,
    save_interface: Optional[SaveInterface] = None,
    print_timing: bool = True,
    use_colors: bool = False,
) -> None:
    """Run the main control loop.

    Args:
        env: Robot environment
        agent: Agent for control
        save_interface: Optional save interface for data collection
        print_timing: Whether to print timing information
        use_colors: Whether to use colored terminal output
    """
    # Check if we can use colors
    colors_available = False
    if use_colors:
        try:
            from termcolor import colored

            colors_available = True
            start_msg = colored("\nStart 🚀🚀🚀", color="green", attrs=["bold"])
        except ImportError:
            start_msg = "\nStart 🚀🚀🚀"
    else:
        start_msg = "\nStart 🚀🚀🚀"

    print(start_msg)

    start_time = time.time()
    obs = env.get_obs()

    while True:
        if print_timing:
            num = time.time() - start_time
            message = f"\rTime passed: {round(num, 2)}          "

            if colors_available:
                print(
                    colored(message, color="white", attrs=["bold"]), end="", flush=True
                )
            else:
                print(message, end="", flush=True)

        action = agent.act(obs)

        # Handle save interface
        if save_interface is not None:
            result = save_interface.update(obs, action)
            if result == "quit":
                break

        obs = env.step(action)
