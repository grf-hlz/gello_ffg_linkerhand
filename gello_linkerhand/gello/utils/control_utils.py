"""Shared utilities for robot control loops."""

import datetime
import fcntl
import json
import shutil
import time
from pathlib import Path
from typing import Any, Callable, Dict, Optional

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
        kb_interface: Optional[Any] = None,
    ):
        """Initialize save interface.

        Args:
            data_dir: Base directory for saving data
            agent_name: Name of agent (used for subdirectory)
            expand_user: Whether to expand ~ in data_dir path
        """
        from gello.data_utils.keyboard_interface import KBReset

        self._owns_keyboard = kb_interface is None
        self.kb_interface = KBReset() if kb_interface is None else kb_interface
        self._closed = False
        self.data_dir = Path(data_dir).expanduser() if expand_user else Path(data_dir)
        self.agent_name = agent_name
        self.save_path: Optional[Path] = None

        print("Save interface enabled. Use keyboard controls:")
        print("  S: Start recording")
        print("  Q: Stop recording")

    def update(
        self,
        obs: Dict[str, Any],
        action: np.ndarray,
        keyboard_state: Optional[str] = None,
    ) -> Optional[str]:
        """Update save interface and handle saving.

        Args:
            obs: Current observations
            action: Current action

        Returns:
            Optional[str]: "quit" if user wants to exit, None otherwise
        """
        from gello.data_utils.format_obs import save_frame

        dt = datetime.datetime.now()
        state = (
            self.kb_interface.update()
            if keyboard_state is None
            else keyboard_state
        )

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

    def close(self) -> None:
        if self._closed:
            return
        if self._owns_keyboard:
            close_keyboard = getattr(self.kb_interface, "close", None)
            if close_keyboard is not None:
                close_keyboard()
        self._closed = True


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
        kb_interface: Optional[Any] = None,
        dataset_root: Optional[Path] = None,
    ):
        from gello.data_utils.keyboard_interface import KBReset
        from lerobot.datasets.lerobot_dataset import HF_LEROBOT_HOME, LeRobotDataset

        if fps <= 0:
            raise ValueError("LeRobot fps 必须大于 0")

        self._owns_keyboard = kb_interface is None
        self.kb_interface = KBReset() if kb_interface is None else kb_interface
        self.is_recording = False
        self.task_name = task_name
        self.collect_touch = collect_touch
        self.fps = int(fps)
        self.repo_id = repo_id
        self._dataset_class = LeRobotDataset
        self._closed = False
        self._frame_period = 1.0 / self.fps
        self._next_frame_monotonic: Optional[float] = None

        # 只定义业务字段。timestamp / frame_index / episode_index / task_index
        # 属于 LeRobot 的 DEFAULT_FEATURES，由框架自动管理，不需要也不能在此覆盖。
        features = build_lerobot_features(self.collect_touch)
        self.expected_features = features

        self.dataset_path = (
            Path(dataset_root)
            if dataset_root is not None
            else Path(HF_LEROBOT_HOME) / repo_id
        )
        self._dataset_lock_file = None
        try:
            self._acquire_dataset_lock()
            existing_totals = self._read_existing_dataset_totals()
            if existing_totals == (0, 0):
                self._reset_empty_dataset_in_place()
                print(
                    "\n[LeRobot] ♻️ 检测到上次中断留下的 "
                    "0 Episode / 0 Frame 数据集；"
                    f"已在原目录 {self.dataset_path} 清理未完成缓存并恢复，"
                    "不会创建 .incomplete-* 目录。"
                )
                self._create_dataset()
            elif self.dataset_path.exists():
                print(
                    f"\n[LeRobot] 📂 发现已有数据集，开启【追加模式】 ({repo_id})"
                )
                self._open_existing_dataset()
            else:
                print(f"\n[LeRobot] ✨ 创建【全新】数据集 ({repo_id})")
                self._create_dataset()
        except BaseException:
            self._release_dataset_lock()
            if self._owns_keyboard:
                close_keyboard = getattr(self.kb_interface, "close", None)
                if close_keyboard is not None:
                    close_keyboard()
            raise

        print(
            "操作指南: \n"
            "  按 [S] 键开始录制一个 Episode\n"
            "  按 [Q] 键停止录制（回到待机）\n"
            "  按 [Space] 键让 UR5 回安全姿态并保持暂停\n"
            "  按 [Esc] 键退出程序（若正在录制则先自动保存）"
        )

    def _acquire_dataset_lock(self) -> None:
        """Prevent two recorder processes from mutating one repo_id."""

        self.dataset_path.parent.mkdir(parents=True, exist_ok=True)
        lock_path = self.dataset_path.parent / f".{self.dataset_path.name}.lock"
        lock_file = lock_path.open("a+", encoding="utf-8")
        try:
            fcntl.flock(lock_file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            lock_file.close()
            raise RuntimeError(
                f"数据集 {self.repo_id} 正被另一个采集进程使用；"
                "请先关闭另一个进程，禁止并发写入同一 repo_id。"
            ) from exc
        self._dataset_lock_file = lock_file

    def _release_dataset_lock(self) -> None:
        lock_file = self._dataset_lock_file
        if lock_file is None:
            return
        try:
            fcntl.flock(lock_file.fileno(), fcntl.LOCK_UN)
        finally:
            lock_file.close()
            self._dataset_lock_file = None

    def _read_existing_dataset_totals(
        self,
    ) -> Optional[tuple[int, int]]:
        if not self.dataset_path.exists():
            return None
        info_path = self.dataset_path / "meta" / "info.json"
        if not info_path.is_file():
            return None
        try:
            with info_path.open(encoding="utf-8") as info_file:
                info = json.load(info_file)
            return int(info["total_episodes"]), int(info["total_frames"])
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            return None

    def _reset_empty_dataset_in_place(self) -> None:
        """Discard only a verified zero-frame dataset at the same root path."""

        if not self.dataset_path.is_dir():
            raise RuntimeError(
                f"0 Episode 数据集路径不是目录: {self.dataset_path}"
            )
        # Re-read immediately before removal so this guard also protects
        # against accidental calls on a dataset containing completed frames.
        if self._read_existing_dataset_totals() != (0, 0):
            raise RuntimeError(
                "仅允许原地恢复 total_episodes=0 且 total_frames=0 的数据集"
            )
        shutil.rmtree(self.dataset_path)

    def _create_dataset(self) -> None:
        self.dataset = self._dataset_class.create(
            repo_id=self.repo_id,
            root=self.dataset_path,
            fps=self.fps,
            features=self.expected_features,
            robot_type="ur5_linkerhand_o6",
        )

    def _open_existing_dataset(self) -> None:
        """Open a finalized local dataset and prepare its next episode."""

        self.dataset = self._dataset_class(
            self.repo_id,
            root=self.dataset_path,
        )
        self._validate_existing_dataset()

        # A hard interruption while recording can leave PNGs for the next
        # unsaved episode. They are not referenced by metadata and must not be
        # mixed into the next attempt with the same episode index.
        self.dataset.episode_buffer = self.dataset.create_episode_buffer()
        self.dataset.clear_episode_buffer(delete_images=True)

    def _save_current_episode(self) -> int:
        """Save one episode into the currently open LeRobot v3 batch."""

        self.dataset.save_episode()
        # Keep the writers open for the rest of this collection batch. LeRobot
        # v3 then appends subsequent episodes to the current Parquet/video file
        # until its configured size threshold is reached. Esc, normal Ctrl-C,
        # or close() finalizes the whole batch exactly once.
        return int(self.dataset.num_episodes)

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

    def update(
        self,
        obs: Dict[str, Any],
        action: np.ndarray,
        keyboard_state: Optional[str] = None,
    ) -> Optional[str]:
        # 每帧调用一次，轮询键盘状态，驱动录制状态机。
        # 状态机流转：
        #   待机(normal) --[S键]--> 录制中(start→save) --[Q键]--> 待机(normal)
        #                                                --[Esc键]--> 退出(quit)
        if self._closed:
            raise RuntimeError("LeRobotSaveInterface 已关闭")
        state = (
            self.kb_interface.update()
            if keyboard_state is None
            else keyboard_state
        )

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
            # 可能耗时数秒），但保持当前批次的 writer 打开，让后续 Episode
            # 按 LeRobot v3 规则合并写入当前 Parquet/MP4。
            print("[LeRobot] ⏹️ 保存当前 Episode (编码视频中)...")
            completed_episodes = self._save_current_episode()
            self.is_recording = False
            self._next_frame_monotonic = None
            print(
                "[LeRobot] ✅ Episode 已加入当前采集批次！当前数据集共 "
                f"【{completed_episodes}】 条轨迹；可继续按 S 录制，"
                "或按 Esc/Ctrl+C 正常结束批次并统一 finalize。"
            )

        elif state == "quit":
            # Esc 键按下时触发。若正在录制则先保存当前 Episode，再通知控制循环退出。
            if self.is_recording:
                print("[LeRobot] ⏹️ 保存当前 Episode (编码视频中)...")
                self._save_current_episode()
                self.is_recording = False
                self._next_frame_monotonic = None
            self.close()
            print("[LeRobot] ✅ 退出程序。")
            return "quit"

        return None

    def close(self) -> None:
        """Discard an incomplete episode and finalize all completed data."""

        if self._closed:
            return

        try:
            episode_buffer = getattr(self.dataset, "episode_buffer", None)
            pending_frames = (
                int(episode_buffer.get("size", 0))
                if isinstance(episode_buffer, dict)
                else 0
            )
            if pending_frames > 0:
                print(
                    "[LeRobot] 中断发生在 Episode 录制中；"
                    f"丢弃 {pending_frames} 帧未完成数据，保留此前已完成轨迹。"
                )
                self.dataset.clear_episode_buffer(delete_images=True)
            self.dataset.finalize()
            print(
                "[LeRobot] ✅ 当前采集批次已 finalize；数据集共 "
                f"【{int(self.dataset.num_episodes)}】 条轨迹。"
                "下次可用同一 repo_id 在原目录继续追加。"
            )
        finally:
            self.is_recording = False
            self._next_frame_monotonic = None
            if self._owns_keyboard:
                close_keyboard = getattr(self.kb_interface, "close", None)
                if close_keyboard is not None:
                    close_keyboard()
            self._release_dataset_lock()
            self._closed = True


def run_control_loop(
    env: RobotEnv,
    agent: Agent,
    save_interface: Optional[SaveInterface] = None,
    print_timing: bool = True,
    use_colors: bool = False,
    keyboard_interface: Optional[Any] = None,
    arm_safety_controller: Optional[Any] = None,
    arm_toggle_source: Optional[Callable[[], bool]] = None,
) -> None:
    """Run the main control loop.

    Args:
        env: Robot environment
        agent: Agent for control
        save_interface: Optional save interface for data collection
        print_timing: Whether to print timing information
        use_colors: Whether to use colored terminal output
        keyboard_interface: Shared keyboard interface for global control events
        arm_safety_controller: Optional arm pause/home state machine
        arm_toggle_source: Callable that consumes a GELLO gripper press event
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

    try:
        while True:
            if print_timing:
                num = time.time() - start_time
                message = f"\rTime passed: {round(num, 2)}          "

                if colors_available:
                    print(
                        colored(message, color="white", attrs=["bold"]),
                        end="",
                        flush=True,
                    )
                else:
                    print(message, end="", flush=True)

            keyboard_state = (
                keyboard_interface.update()
                if keyboard_interface is not None
                else None
            )
            action = agent.act(obs)

            toggle_pause_requested = (
                bool(arm_toggle_source())
                if arm_toggle_source is not None
                else False
            )
            reset_requested = False
            if keyboard_interface is not None:
                consume_reset = getattr(
                    keyboard_interface, "consume_reset_arm_request", None
                )
                if consume_reset is not None:
                    reset_requested = bool(consume_reset())

            if arm_safety_controller is not None:
                action = arm_safety_controller.filter_action(
                    obs,
                    action,
                    toggle_pause_requested=toggle_pause_requested,
                    reset_requested=reset_requested,
                )

            # Record the action actually sent to the follower, including pause
            # and homing targets, rather than the raw leader request.
            if save_interface is not None:
                result = save_interface.update(
                    obs,
                    action,
                    keyboard_state=keyboard_state,
                )
                if result == "quit":
                    break
            elif keyboard_state == "quit":
                break

            obs = env.step(action)
    finally:
        if save_interface is not None:
            close_save_interface = getattr(save_interface, "close", None)
            if close_save_interface is not None:
                close_save_interface()
