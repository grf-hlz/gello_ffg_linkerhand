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
DEFAULT_LEROBOT_IMAGE_WRITER_THREADS = 8
DEFAULT_TIMING_PRINT_HZ = 2.0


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
        elif state in ("keep_episode", "delete_episode"):
            # These states belong to LeRobot's post-Episode review flow.
            # The legacy frame-directory recorder has nothing to confirm.
            pass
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

    def get_dashboard_status(self) -> Dict[str, Any]:
        """Return a read-only summary consumed by the Pygame dashboard."""

        return {
            "recorder_mode": "closed"
            if self._closed
            else ("recording" if self.save_path is not None else "idle"),
            "episode_index": None,
            "completed_episodes": None,
            "recorded_frames": None,
        }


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
RECORDING_CAMERA_NAMES = ("wrist", "base")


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
        image_writer_threads: int = DEFAULT_LEROBOT_IMAGE_WRITER_THREADS,
        require_camera_frame_metadata: bool = False,
    ):
        from gello.data_utils.keyboard_interface import KBReset
        from lerobot.datasets.lerobot_dataset import HF_LEROBOT_HOME, LeRobotDataset

        if fps <= 0:
            raise ValueError("LeRobot fps 必须大于 0")
        if image_writer_threads < 0:
            raise ValueError("LeRobot 图像写入线程数不能小于 0")

        self._owns_keyboard = kb_interface is None
        self.kb_interface = KBReset() if kb_interface is None else kb_interface
        self.is_recording = False
        self.task_name = task_name
        self.collect_touch = collect_touch
        self.fps = int(fps)
        self.repo_id = repo_id
        self.image_writer_threads = int(image_writer_threads)
        self.require_camera_frame_metadata = bool(require_camera_frame_metadata)
        self._dataset_class = LeRobotDataset
        self._closed = False
        self._frame_period = 1.0 / self.fps
        self._next_frame_monotonic: Optional[float] = None
        self._episode_pending_decision = False
        self._reset_recording_diagnostics()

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

        if self.image_writer_threads > 0:
            print(
                "[LeRobot] ⚡ 两路图像异步写入已启用: "
                f"{self.image_writer_threads} threads"
            )
        else:
            print(
                "[LeRobot] ⚠️ 当前为同步图像写入模式；"
                "两路 640×480 相机可能阻塞 30 fps 采集。"
            )
        print(
            "操作指南: \n"
            "  按 [S] 键开始录制一个 Episode\n"
            "  按 [Q] 键停止录制并查看当前 Episode 诊断\n"
            "  诊断后按 [K] 保留并保存，按 [D] 删除当前 Episode\n"
            "  按 [Space] 键让 UR5 回安全姿态并保持暂停\n"
            "  按 [Esc] 键退出程序（录制中或待确认时自动保留）"
        )
        enable_episode_review = getattr(
            self.kb_interface,
            "enable_episode_review",
            None,
        )
        if callable(enable_episode_review):
            enable_episode_review()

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
            image_writer_threads=self.image_writer_threads,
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
        self._clear_current_episode_buffer()
        if self.image_writer_threads > 0:
            self.dataset.start_image_writer(
                num_processes=0,
                num_threads=self.image_writer_threads,
            )

    def _clear_current_episode_buffer(self) -> None:
        """Clear one unsaved episode, including temporary video-frame PNGs.

        LeRobot 0.4.4 ``clear_episode_buffer(delete_images=True)`` only
        removes directories for ``dtype=image`` features. Our cameras use
        ``dtype=video``, so their PNG directories must be removed explicitly
        after LeRobot has waited for the asynchronous image writer.
        """

        episode_buffer = getattr(self.dataset, "episode_buffer", None)
        episode_index = (
            episode_buffer.get("episode_index")
            if isinstance(episode_buffer, dict)
            else None
        )
        if isinstance(episode_index, np.ndarray):
            episode_index = (
                episode_index.item()
                if episode_index.size == 1
                else episode_index[0]
            )

        video_image_dirs = []
        meta = getattr(self.dataset, "meta", None)
        get_image_file_dir = getattr(self.dataset, "_get_image_file_dir", None)
        if episode_index is not None and callable(get_image_file_dir):
            for video_key in getattr(meta, "video_keys", ()):
                video_image_dirs.append(
                    get_image_file_dir(int(episode_index), video_key)
                )

        # This call waits for the asynchronous writer before resetting the
        # buffer. Delete video PNG directories only after that wait completes.
        self.dataset.clear_episode_buffer(delete_images=True)
        for image_dir in video_image_dirs:
            if image_dir.is_dir():
                shutil.rmtree(image_dir)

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

    @staticmethod
    def _camera_frame_identity(
        obs: Dict[str, Any],
    ) -> Optional[tuple[int, ...]]:
        """Return both source frame numbers, or None for a legacy camera path."""

        keys = [f"{name}_frame_number" for name in RECORDING_CAMERA_NAMES]
        present = [key in obs for key in keys]
        if not any(present):
            return None
        if not all(present):
            missing = [key for key, exists in zip(keys, present) if not exists]
            raise ValueError(f"相机帧元数据不完整，缺少 {missing}")

        frame_numbers = []
        for key in keys:
            value = np.asarray(obs[key]).reshape(-1)
            if value.size != 1 or not np.isfinite(value[0]):
                raise ValueError(f"{key} 必须是有限标量")
            frame_number = int(value[0])
            if float(value[0]) != float(frame_number) or frame_number < 0:
                raise ValueError(f"{key} 必须是非负整数，收到 {value[0]}")
            frame_numbers.append(frame_number)

        for name in RECORDING_CAMERA_NAMES:
            timestamp_key = f"{name}_hardware_timestamp_ms"
            if timestamp_key not in obs:
                continue
            timestamp = np.asarray(obs[timestamp_key]).reshape(-1)
            if timestamp.size != 1 or not np.isfinite(timestamp[0]):
                raise ValueError(f"{timestamp_key} 必须是有限标量")
        return tuple(frame_numbers)

    def _reset_recording_diagnostics(self) -> None:
        """Reset wall-clock-only counters without touching saved data."""

        self._recording_started_monotonic: Optional[float] = None
        self._last_recorded_frame_monotonic: Optional[float] = None
        self._recorded_frame_count = 0
        self._missed_frame_deadlines = 0
        self._max_schedule_lateness_s = 0.0
        self._max_frame_interval_s = 0.0
        self._camera_frame_gate_enabled = False
        self._last_recorded_camera_frames: Optional[tuple[int, ...]] = None

    def _start_recording_diagnostics(
        self,
        frame_monotonic: float,
        camera_frames: Optional[tuple[int, ...]],
    ) -> None:
        self._reset_recording_diagnostics()
        self._recording_started_monotonic = frame_monotonic
        self._last_recorded_frame_monotonic = frame_monotonic
        self._recorded_frame_count = 1
        self._camera_frame_gate_enabled = camera_frames is not None
        self._last_recorded_camera_frames = camera_frames

    def _camera_frames_advanced(
        self,
        obs: Dict[str, Any],
    ) -> tuple[bool, Optional[tuple[int, ...]]]:
        camera_frames = self._camera_frame_identity(obs)
        if not self._camera_frame_gate_enabled:
            return True, camera_frames
        if camera_frames is None:
            raise ValueError("录制中相机帧元数据丢失")

        previous = self._last_recorded_camera_frames
        if previous is None:
            raise RuntimeError("相机新帧门控状态异常")
        if any(current < last for current, last in zip(camera_frames, previous)):
            raise ValueError(
                "录制中相机 frame_number 回退："
                f"previous={previous}, current={camera_frames}"
            )
        return (
            all(current > last for current, last in zip(camera_frames, previous)),
            camera_frames,
        )

    def _note_scheduled_frame(
        self,
        frame_monotonic: float,
        scheduled_monotonic: float,
        elapsed_deadlines: int,
    ) -> None:
        """Account for one saved frame and any deadlines skipped before it."""

        previous_frame = self._last_recorded_frame_monotonic
        if previous_frame is not None:
            self._max_frame_interval_s = max(
                self._max_frame_interval_s,
                frame_monotonic - previous_frame,
            )
        self._last_recorded_frame_monotonic = frame_monotonic
        self._recorded_frame_count += 1
        self._missed_frame_deadlines += max(0, elapsed_deadlines - 1)
        self._max_schedule_lateness_s = max(
            self._max_schedule_lateness_s,
            frame_monotonic - scheduled_monotonic,
        )

    def _print_recording_diagnostics(
        self,
        stopped_monotonic: float,
        outcome: str,
    ) -> None:
        """Print the real-time cadence; LeRobot timestamps remain unchanged."""

        started = self._recording_started_monotonic
        last_frame = self._last_recorded_frame_monotonic
        if started is None or last_frame is None:
            return

        wall_duration_s = max(0.0, stopped_monotonic - started)
        frame_span_s = max(0.0, last_frame - started)
        effective_fps = (
            (self._recorded_frame_count - 1) / frame_span_s
            if self._recorded_frame_count >= 2 and frame_span_s > 0.0
            else None
        )
        scheduled_slots = (
            self._recorded_frame_count + self._missed_frame_deadlines
        )
        missed_ratio = (
            self._missed_frame_deadlines / scheduled_slots
            if scheduled_slots > 0
            else 0.0
        )

        if outcome.startswith("已丢弃"):
            judgment = f"⚠️ 本 Episode {outcome}；诊断仅供排查，数据未保留。"
        elif self._recorded_frame_count < 2:
            judgment = "⚠️ 样本不足：至少录制 2 帧才能判断实际墙钟帧率。"
        elif self._missed_frame_deadlines > 0:
            judgment = (
                "⚠️ 异常：检测到采样时间点被跳过，实际采集曾低于目标帧率。"
            )
        elif (
            frame_span_s >= 1.0
            and effective_fps is not None
            and effective_fps < self.fps * 0.98
        ):
            judgment = (
                "⚠️ 注意：未跨过调度点，但有效墙钟帧率低于目标值的 98%。"
            )
        else:
            judgment = "✅ 正常：未检测到被跳过的采样时间点。"

        effective_fps_text = (
            f"{effective_fps:.3f} fps"
            if effective_fps is not None
            else "无法计算（少于 2 帧）"
        )
        max_interval_text = (
            f"{self._max_frame_interval_s * 1000.0:.3f} ms"
            if self._recorded_frame_count >= 2
            else "无法计算（少于 2 帧）"
        )
        print(
            "\n[LeRobot] 📊 Episode 采集时序诊断\n"
            f"  本回合状态: {outcome}\n"
            f"  目标帧率: {self.fps} fps "
            f"(周期 {self._frame_period * 1000.0:.3f} ms)\n"
            f"  录制墙钟时长: {wall_duration_s:.3f} s\n"
            f"  已采集帧数: {self._recorded_frame_count}\n"
            f"  有效墙钟帧率: {effective_fps_text}\n"
            f"  错过采样点: {self._missed_frame_deadlines} "
            f"({missed_ratio * 100.0:.3f}%)\n"
            f"  最大调度延迟: {self._max_schedule_lateness_s * 1000.0:.3f} ms\n"
            f"  最大相邻帧间隔: {max_interval_text}\n"
            f"  判断: {judgment}"
        )

    def _abort_invalid_episode(self, missing: str) -> None:
        stopped_monotonic = time.monotonic()
        print(
            f"[LeRobot] {missing}中断；丢弃当前未完成 Episode，"
            "禁止写入陈旧或占位数据。"
        )
        self.dataset.clear_episode_buffer()
        self._print_recording_diagnostics(
            stopped_monotonic,
            outcome=f"已丢弃（{missing}中断）",
        )
        self.is_recording = False
        self._next_frame_monotonic = None
        self._episode_pending_decision = False
        self._reset_recording_diagnostics()

    def get_dashboard_status(self) -> Dict[str, Any]:
        """Expose recorder progress without giving the GUI mutation access."""

        dataset = getattr(self, "dataset", None)
        completed = int(getattr(dataset, "num_episodes", 0))
        if self._closed:
            mode = "closed"
        elif self._episode_pending_decision:
            mode = "review"
        elif self.is_recording:
            mode = "recording"
        else:
            mode = "idle"
        return {
            "recorder_mode": mode,
            "episode_index": completed + 1,
            "completed_episodes": completed,
            "recorded_frames": int(self._recorded_frame_count),
            "target_fps": int(getattr(self, "fps", 0)),
            "task_name": str(getattr(self, "task_name", "Teleoperation")),
        }

    def _show_dashboard_notice(self, message: str) -> None:
        show_notice = getattr(
            getattr(self, "kb_interface", None),
            "show_notice",
            None,
        )
        if callable(show_notice):
            show_notice(message)

    def _clear_dashboard_notice(self) -> None:
        clear_notice = getattr(
            getattr(self, "kb_interface", None),
            "clear_notice",
            None,
        )
        if callable(clear_notice):
            clear_notice()

    def update(
        self,
        obs: Dict[str, Any],
        action: np.ndarray,
        keyboard_state: Optional[str] = None,
    ) -> Optional[str]:
        # 每帧调用一次，轮询键盘状态，驱动录制状态机。
        # 状态机流转：
        #   待机 --[S]--> 录制中(start→save) --[Q]--> 等待确认
        #                                        --[K]--> 保存后待机
        #                                        --[D]--> 删除后待机
        #   录制中/等待确认 --[Esc]--> 自动保留后退出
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
            if self._episode_pending_decision:
                print(
                    "[LeRobot] 当前 Episode 正在等待确认；"
                    "请先按 [K] 保留或按 [D] 删除，之后才能按 S 录制下一条。"
                )
            elif not self.is_recording:
                if not inputs_ready:
                    print(f"[LeRobot] {missing_input}未就绪，拒绝开始录制。")
                    return None
                current_count = self.dataset.num_episodes + 1
                camera_frames = self._camera_frame_identity(obs)
                if (
                    self.require_camera_frame_metadata
                    and camera_frames is None
                ):
                    print(
                        "[LeRobot] wrist/base frame_number 未就绪，"
                        "拒绝开始录制，避免重复旧画面。"
                    )
                    return None
                print(f"\n[LeRobot] 🎥 开始录制第 【{current_count}】 条 Episode...")
                self.is_recording = True
                first_frame_monotonic = time.monotonic()
                self._add_frame(obs, action)
                self._start_recording_diagnostics(
                    first_frame_monotonic,
                    camera_frames,
                )
                if self._camera_frame_gate_enabled:
                    print(
                        "[LeRobot] 🎞️ 双相机新帧门控已启用；"
                        "wrist/base frame_number 均前进后才写入下一帧。"
                    )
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
                try:
                    cameras_advanced, camera_frames = (
                        self._camera_frames_advanced(obs)
                    )
                except (TypeError, ValueError) as exc:
                    self._abort_invalid_episode(f"相机帧元数据异常: {exc}")
                    return None
                if not cameras_advanced:
                    # Keep the current deadline pending and retry with the next
                    # observation. Never duplicate a cached source image just
                    # to fill a nominal 30 fps slot.
                    return None
                scheduled_monotonic = self._next_frame_monotonic
                self._add_frame(obs, action)
                self._last_recorded_camera_frames = camera_frames
                # Advance on the ideal fps grid instead of resetting to `now`.
                # This avoids turning 30 fps into 25 fps in a 100 Hz loop.
                elapsed_deadlines = 0
                while self._next_frame_monotonic <= now:
                    self._next_frame_monotonic += self._frame_period
                    elapsed_deadlines += 1
                self._note_scheduled_frame(
                    now,
                    scheduled_monotonic,
                    elapsed_deadlines,
                )

        elif state == "normal" and self.is_recording:
            # Q 键按下时停止采样并进入非阻塞确认状态。此时 Episode 仍只在
            # LeRobot buffer/临时图片中，尚未编码或写入数据集，因此 D 可以
            # 安全删除而不需要改写已经合并的 Parquet/MP4。
            stopped_monotonic = time.monotonic()
            self.is_recording = False
            self._next_frame_monotonic = None
            self._episode_pending_decision = True
            self._print_recording_diagnostics(
                stopped_monotonic,
                outcome="待确认（K 保留 / D 删除）",
            )
            print(
                "[LeRobot] ⏸️ 当前 Episode 尚未写入数据集：\n"
                "  按 [K]：保留并编码保存\n"
                "  按 [D]：删除本条 Episode\n"
                "  等待选择期间遥操继续运行；编码保存可能耗时数秒。"
            )

        elif state == "keep_episode" and self._episode_pending_decision:
            print("[LeRobot] ⏹️ 保留当前 Episode (编码视频中)...")
            self._show_dashboard_notice("K · ENCODING AND SAVING EPISODE…")
            try:
                completed_episodes = self._save_current_episode()
            finally:
                self._clear_dashboard_notice()
            self._episode_pending_decision = False
            self._reset_recording_diagnostics()
            print(
                "[LeRobot] ✅ Episode 已加入当前采集批次！当前数据集共 "
                f"【{completed_episodes}】 条轨迹；可继续按 S 录制，"
                "或按 Esc/Ctrl+C 正常结束批次并统一 finalize。"
            )

        elif state == "delete_episode" and self._episode_pending_decision:
            pending_frames = int(self.dataset.episode_buffer.get("size", 0))
            self._clear_current_episode_buffer()
            self._episode_pending_decision = False
            self._reset_recording_diagnostics()
            print(
                "[LeRobot] 🗑️ 当前 Episode 已删除且未写入数据集 "
                f"（清理 {pending_frames} 帧）；历史 Episode 不受影响。"
            )

        elif state == "quit":
            # Esc 键退出时采用保守策略：录制中或已经按 Q 等待确认的
            # Episode 都自动保留，避免退出事件造成不可恢复的数据丢失。
            self._show_dashboard_notice(
                "ESC · FINALIZING DATASET AND EXITING…"
            )
            if self.is_recording:
                stopped_monotonic = time.monotonic()
                print("[LeRobot] ⏹️ 保存当前 Episode (编码视频中)...")
                self._save_current_episode()
                self._print_recording_diagnostics(
                    stopped_monotonic,
                    outcome="已保存",
                )
                self.is_recording = False
                self._next_frame_monotonic = None
                self._reset_recording_diagnostics()
            elif self._episode_pending_decision:
                print(
                    "[LeRobot] Esc 退出：自动保留等待确认的当前 Episode "
                    "(编码视频中)..."
                )
                self._save_current_episode()
                self._episode_pending_decision = False
                self._reset_recording_diagnostics()
            self.close()
            print("[LeRobot] ✅ 退出程序。")
            return "quit"

        return None

    def close(self) -> None:
        """Resolve pending review, discard incomplete data, and finalize."""

        if self._closed:
            return

        try:
            if self._episode_pending_decision:
                print(
                    "[LeRobot] 程序关闭：自动保留已经按 Q、但尚未按 K/D "
                    "确认的当前 Episode (编码视频中)..."
                )
                self._save_current_episode()
                self._episode_pending_decision = False
                self._reset_recording_diagnostics()

            episode_buffer = getattr(self.dataset, "episode_buffer", None)
            pending_frames = (
                int(episode_buffer.get("size", 0))
                if isinstance(episode_buffer, dict)
                else 0
            )
            if pending_frames > 0:
                stopped_monotonic = time.monotonic()
                print(
                    "[LeRobot] 中断发生在 Episode 录制中；"
                    f"丢弃 {pending_frames} 帧未完成数据，保留此前已完成轨迹。"
                )
                self._clear_current_episode_buffer()
                if self.is_recording:
                    self._print_recording_diagnostics(
                        stopped_monotonic,
                        outcome="已丢弃（程序中断）",
                    )
            self.dataset.finalize()
            print(
                "[LeRobot] ✅ 当前采集批次已 finalize；数据集共 "
                f"【{int(self.dataset.num_episodes)}】 条轨迹。"
                "下次可用同一 repo_id 在原目录继续追加。"
            )
        finally:
            stop_image_writer = getattr(
                getattr(self, "dataset", None),
                "stop_image_writer",
                None,
            )
            if callable(stop_image_writer):
                stop_image_writer()
            self.is_recording = False
            self._next_frame_monotonic = None
            self._episode_pending_decision = False
            self._reset_recording_diagnostics()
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
    timing_print_hz: float = DEFAULT_TIMING_PRINT_HZ,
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
        timing_print_hz: Maximum terminal timing refresh rate
    """
    if print_timing and timing_print_hz <= 0:
        raise ValueError("timing_print_hz 必须大于 0")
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

    start_time = time.monotonic()
    next_timing_print = start_time
    timing_print_period = 1.0 / timing_print_hz if print_timing else 0.0
    obs = env.get_obs()

    try:
        while True:
            loop_now = time.monotonic()
            if print_timing:
                now = loop_now
                if now >= next_timing_print:
                    num = now - start_time
                    message = f"\rTime passed: {round(num, 2)}          "

                    if colors_available:
                        print(
                            colored(message, color="white", attrs=["bold"]),
                            end="",
                            flush=True,
                        )
                    else:
                        print(message, end="", flush=True)
                    while next_timing_print <= now:
                        next_timing_print += timing_print_period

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
            result = None
            if save_interface is not None:
                result = save_interface.update(
                    obs,
                    action,
                    keyboard_state=keyboard_state,
                )
            elif keyboard_state == "quit":
                result = "quit"

            render_dashboard = getattr(
                keyboard_interface,
                "render",
                None,
            )
            if callable(render_dashboard):
                if save_interface is None:
                    recorder_status = {"recorder_mode": "disabled"}
                    task_name = "Teleoperation"
                else:
                    get_status = getattr(
                        save_interface,
                        "get_dashboard_status",
                        None,
                    )
                    recorder_status = (
                        get_status() if callable(get_status) else {}
                    )
                    task_name = str(
                        getattr(save_interface, "task_name", "Teleoperation")
                    )
                mode = getattr(arm_safety_controller, "mode", None)
                arm_mode = getattr(mode, "value", None)
                render_dashboard(
                    obs,
                    recorder_status=recorder_status,
                    arm_mode=arm_mode,
                    task_name=task_name,
                    runtime_seconds=loop_now - start_time,
                )

            if result == "quit":
                break

            obs = env.step(action)
    finally:
        if save_interface is not None:
            close_save_interface = getattr(save_interface, "close", None)
            if close_save_interface is not None:
                close_save_interface()
