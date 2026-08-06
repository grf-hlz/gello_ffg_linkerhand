import io
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from gello.data_utils.keyboard_interface import (
    KEY_DELETE_EPISODE,
    KEY_KEEP_EPISODE,
    KEY_QUIT_RECORDING,
    KEY_START,
    KBReset,
)
from gello.utils.control_utils import LeRobotSaveInterface, run_control_loop


class LeRobotRecordingDiagnosticsTest(unittest.TestCase):
    def _interface(self, fps: int = 10) -> LeRobotSaveInterface:
        interface = LeRobotSaveInterface.__new__(LeRobotSaveInterface)
        interface._closed = False
        interface.is_recording = False
        interface.collect_touch = False
        interface.require_camera_frame_metadata = False
        interface.fps = fps
        interface._frame_period = 1.0 / fps
        interface._next_frame_monotonic = None
        interface._episode_pending_decision = False
        interface.dataset = SimpleNamespace(
            num_episodes=0,
            episode_buffer={"size": 0},
            clear_episode_buffer=lambda delete_images=False: None,
        )
        interface._add_frame = lambda obs, action: None
        interface._save_current_episode = lambda: 1
        interface._reset_recording_diagnostics()
        return interface

    def test_reports_skipped_deadlines_and_effective_wall_clock_fps(self) -> None:
        interface = self._interface(fps=10)
        output = io.StringIO()

        # Start at 0.0 s, save at the 0.1 s deadline, then stall until
        # 0.41 s. The current frame covers one deadline and the 0.3/0.4 s
        # deadlines are skipped, so exactly two missed slots must be reported.
        with patch(
            "gello.utils.control_utils.time.monotonic",
            side_effect=[0.0, 0.0, 0.1, 0.41, 0.42],
        ), redirect_stdout(output):
            interface.update({}, np.zeros(1), keyboard_state="start")
            interface.update({}, np.zeros(1), keyboard_state="save")
            interface.update({}, np.zeros(1), keyboard_state="save")
            interface.update({}, np.zeros(1), keyboard_state="normal")

        report = output.getvalue()
        self.assertIn("本回合状态: 待确认（K 保留 / D 删除）", report)
        self.assertIn("已采集帧数: 3", report)
        self.assertIn("有效墙钟帧率: 4.878 fps", report)
        self.assertIn("错过采样点: 2 (40.000%)", report)
        self.assertIn("最大调度延迟: 210.000 ms", report)
        self.assertIn("最大相邻帧间隔: 310.000 ms", report)
        self.assertIn("判断: ⚠️ 异常：检测到采样时间点被跳过", report)
        self.assertTrue(interface._episode_pending_decision)

    def test_reports_normal_when_no_deadline_is_skipped(self) -> None:
        interface = self._interface(fps=10)
        output = io.StringIO()

        with patch(
            "gello.utils.control_utils.time.monotonic",
            side_effect=[10.0, 10.0, 10.101, 10.201, 10.25],
        ), redirect_stdout(output):
            interface.update({}, np.zeros(1), keyboard_state="start")
            interface.update({}, np.zeros(1), keyboard_state="save")
            interface.update({}, np.zeros(1), keyboard_state="save")
            interface.update({}, np.zeros(1), keyboard_state="normal")

        report = output.getvalue()
        self.assertIn("错过采样点: 0 (0.000%)", report)
        self.assertIn("判断: ✅ 正常：未检测到被跳过的采样时间点。", report)

    def test_q_waits_for_keep_before_saving_episode(self) -> None:
        interface = self._interface(fps=10)
        save_calls = []
        interface._save_current_episode = lambda: save_calls.append(True) or 1
        output = io.StringIO()

        with patch(
            "gello.utils.control_utils.time.monotonic",
            side_effect=[0.0, 0.0, 0.05],
        ), redirect_stdout(output):
            interface.update({}, np.zeros(1), keyboard_state="start")
            interface.update({}, np.zeros(1), keyboard_state="normal")
            self.assertEqual(save_calls, [])
            self.assertTrue(interface._episode_pending_decision)
            interface.update({}, np.zeros(1), keyboard_state="keep_episode")

        self.assertEqual(save_calls, [True])
        self.assertFalse(interface._episode_pending_decision)
        self.assertIn("Episode 已加入当前采集批次", output.getvalue())

    def test_delete_discards_only_pending_episode(self) -> None:
        interface = self._interface(fps=10)
        clear_calls = []
        interface.dataset.episode_buffer = {"size": 17}
        interface.dataset.clear_episode_buffer = (
            lambda delete_images=False: clear_calls.append(delete_images)
        )
        save_calls = []
        interface._save_current_episode = lambda: save_calls.append(True) or 1
        output = io.StringIO()

        with patch(
            "gello.utils.control_utils.time.monotonic",
            side_effect=[0.0, 0.0, 0.05],
        ), redirect_stdout(output):
            interface.update({}, np.zeros(1), keyboard_state="start")
            interface.update({}, np.zeros(1), keyboard_state="normal")
            interface.update({}, np.zeros(1), keyboard_state="delete_episode")

        self.assertEqual(save_calls, [])
        self.assertEqual(clear_calls, [True])
        self.assertFalse(interface._episode_pending_decision)
        self.assertIn("清理 17 帧", output.getvalue())
        self.assertIn("历史 Episode 不受影响", output.getvalue())

    def test_duplicate_camera_frames_are_not_added(self) -> None:
        interface = self._interface(fps=10)
        recorded_camera_frames = []
        interface._add_frame = lambda obs, action: recorded_camera_frames.append(
            (obs["wrist_frame_number"], obs["base_frame_number"])
        )

        def obs(wrist: int, base: int):
            return {
                "wrist_frame_number": wrist,
                "base_frame_number": base,
                "wrist_hardware_timestamp_ms": wrist * 100.0,
                "base_hardware_timestamp_ms": base * 100.0,
            }

        with patch(
            "gello.utils.control_utils.time.monotonic",
            side_effect=[0.0, 0.0, 0.101, 0.110, 0.120, 0.130],
        ), redirect_stdout(io.StringIO()):
            interface.update(obs(1, 1), np.zeros(1), keyboard_state="start")
            interface.update(obs(1, 1), np.zeros(1), keyboard_state="save")
            interface.update(obs(2, 1), np.zeros(1), keyboard_state="save")
            interface.update(obs(2, 2), np.zeros(1), keyboard_state="save")
            interface.update(obs(2, 2), np.zeros(1), keyboard_state="normal")

        self.assertEqual(recorded_camera_frames, [(1, 1), (2, 2)])
        self.assertEqual(interface._recorded_frame_count, 2)
        self.assertTrue(interface._camera_frame_gate_enabled)

    def test_required_camera_metadata_blocks_recording_start(self) -> None:
        interface = self._interface(fps=10)
        interface.require_camera_frame_metadata = True
        add_calls = []
        interface._add_frame = lambda obs, action: add_calls.append(True)
        output = io.StringIO()

        with redirect_stdout(output):
            interface.update({}, np.zeros(1), keyboard_state="start")

        self.assertEqual(add_calls, [])
        self.assertFalse(interface.is_recording)
        self.assertIn("frame_number 未就绪，拒绝开始录制", output.getvalue())


class ControlLoopTerminalRefreshTest(unittest.TestCase):
    def test_timing_output_is_limited_to_two_hz(self) -> None:
        class FakeEnv:
            def get_obs(self):
                return {}

            def step(self, action):
                del action
                return {}

        class FakeAgent:
            def act(self, obs):
                del obs
                return np.zeros(1)

        class FakeKeyboard:
            def __init__(self):
                self.states = iter(["normal", "normal", "quit"])

            def update(self):
                return next(self.states)

        output = io.StringIO()
        with patch(
            "gello.utils.control_utils.time.monotonic",
            side_effect=[0.0, 0.0, 0.1, 0.51],
        ), redirect_stdout(output):
            run_control_loop(
                FakeEnv(),
                FakeAgent(),
                print_timing=True,
                keyboard_interface=FakeKeyboard(),
                timing_print_hz=2.0,
            )

        self.assertEqual(output.getvalue().count("Time passed:"), 2)


class KeyboardEpisodeReviewTest(unittest.TestCase):
    def _keyboard(self) -> KBReset:
        keyboard = KBReset.__new__(KBReset)
        keyboard._saved = False
        keyboard._episode_review_enabled = False
        keyboard._awaiting_episode_decision = False
        keyboard._reset_arm_requested = False
        keyboard._closed = False
        keyboard._pressed_for_test = []
        keyboard._get_pressed = lambda: keyboard._pressed_for_test
        keyboard._set_color = lambda color: None
        return keyboard

    def test_q_requires_keep_or_delete_without_blocking_next_key(self) -> None:
        keyboard = self._keyboard()
        keyboard.enable_episode_review()

        keyboard._pressed_for_test = [KEY_START]
        self.assertEqual(keyboard.update(), "start")
        self.assertTrue(keyboard._saved)

        keyboard._pressed_for_test = [KEY_QUIT_RECORDING]
        self.assertEqual(keyboard.update(), "normal")
        self.assertTrue(keyboard._awaiting_episode_decision)

        keyboard._pressed_for_test = [KEY_START]
        self.assertEqual(keyboard.update(), "start")
        self.assertFalse(keyboard._saved)
        self.assertTrue(keyboard._awaiting_episode_decision)

        keyboard._pressed_for_test = [KEY_KEEP_EPISODE]
        self.assertEqual(keyboard.update(), "keep_episode")
        self.assertFalse(keyboard._awaiting_episode_decision)

    def test_delete_key_emits_one_decision_event(self) -> None:
        keyboard = self._keyboard()
        keyboard.enable_episode_review()
        keyboard._saved = True

        keyboard._pressed_for_test = [KEY_QUIT_RECORDING]
        self.assertEqual(keyboard.update(), "normal")
        keyboard._pressed_for_test = [KEY_DELETE_EPISODE]
        self.assertEqual(keyboard.update(), "delete_episode")
        keyboard._pressed_for_test = []
        self.assertEqual(keyboard.update(), "normal")


if __name__ == "__main__":
    unittest.main()
