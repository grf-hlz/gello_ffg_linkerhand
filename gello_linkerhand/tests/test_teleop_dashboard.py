import os
import time
import unittest
from types import SimpleNamespace

import numpy as np

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

from gello.data_utils.teleop_dashboard import (  # noqa: E402
    TeleopDashboard,
    TeleopDashboardProcess,
    pygame,
    tactile_heat_color,
)
from gello.utils.control_utils import run_control_loop  # noqa: E402


class TactileColorTest(unittest.TestCase):
    def test_heat_color_clips_raw_sensor_range(self) -> None:
        self.assertEqual(tactile_heat_color(-1), tactile_heat_color(0))
        self.assertEqual(tactile_heat_color(999), tactile_heat_color(255))
        self.assertNotEqual(tactile_heat_color(0), tactile_heat_color(128))
        self.assertNotEqual(tactile_heat_color(128), tactile_heat_color(255))


class TeleopDashboardRenderTest(unittest.TestCase):
    def test_renders_unified_camera_touch_and_status_view(self) -> None:
        dashboard = TeleopDashboard(
            window_size=(1200, 720),
            render_fps=30,
            title="dashboard test",
        )
        try:
            now = time.monotonic()
            observation = {
                "wrist_rgb": np.full((480, 640, 3), [20, 80, 160], np.uint8),
                "base_rgb": np.full((480, 640, 3), [130, 50, 20], np.uint8),
                "wrist_frame_number": 101,
                "base_frame_number": 99,
                "wrist_capture_monotonic": now - 0.01,
                "base_capture_monotonic": now - 0.02,
                "hand_touch": np.arange(200, dtype=np.float32).reshape(5, 10, 4),
                "hand_touch_ready": np.asarray([1.0]),
                "hand_touch_age": np.asarray([0.01]),
            }
            status = {
                "recorder_mode": "recording",
                "episode_index": 12,
                "completed_episodes": 11,
                "recorded_frames": 42,
                "arm_mode": "following",
                "task_name": "pick up the cube",
                "runtime_seconds": 10.0,
                "last_key": "S",
                "last_key_monotonic": now,
            }

            dashboard.render(observation, status, force=True)

            pixels = pygame.surfarray.array3d(dashboard.screen)
            self.assertEqual(dashboard.screen.get_size(), (1200, 720))
            self.assertGreater(np.unique(pixels.reshape(-1, 3), axis=0).shape[0], 20)

            dashboard.show_notice("K · ENCODING EPISODE")
            dashboard.clear_notice()
            dashboard.resize((1000, 640))
            dashboard.render(observation, status, force=True)
            self.assertEqual(dashboard.screen.get_size(), (1000, 640))
        finally:
            dashboard.close()


class TeleopDashboardProcessTest(unittest.TestCase):
    def test_shared_snapshot_and_keys_are_isolated_from_control_process(self) -> None:
        dashboard = TeleopDashboardProcess(
            window_size=(1000, 640),
            render_fps=30,
            title="dashboard process test",
        )
        try:
            self.assertNotEqual(dashboard.pid, os.getpid())
            now = time.monotonic()
            observation = {
                "wrist_rgb": np.full((480, 640, 3), 31, np.uint8),
                "base_rgb": np.full((480, 640, 3), 63, np.uint8),
                "wrist_frame_number": 501,
                "base_frame_number": 502,
                "wrist_capture_monotonic": now,
                "base_capture_monotonic": now,
                "hand_touch": np.arange(200, dtype=np.float32).reshape(5, 10, 4),
                "hand_touch_ready": np.asarray([1.0]),
            }
            status = {
                "recorder_mode": "recording",
                "episode_index": 3,
                "arm_mode": "following",
            }

            # Simulate the renderer reading shared memory.  The producer must
            # drop this visual update instead of waiting in the control loop.
            dashboard._snapshot_lock.acquire()
            try:
                started = time.perf_counter()
                published = dashboard.render(observation, status, force=True)
                elapsed = time.perf_counter() - started
            finally:
                dashboard._snapshot_lock.release()
            self.assertFalse(published)
            self.assertLess(elapsed, 0.05)
            self.assertGreaterEqual(dashboard.dropped_visual_updates, 1)

            self.assertTrue(dashboard.render(observation, status, force=True))
            sequence = dashboard.published_sequence
            self.assertGreater(sequence, 0)
            self.assertTrue(dashboard.wait_until_presented(sequence, timeout=2.0))
            self.assertLess(dashboard.max_publish_duration_ms, 50.0)

            dashboard.show_notice("ENCODING")
            dashboard.clear_notice()
            dashboard._key_queue.put_nowait(pygame.K_s)
            deadline = time.monotonic() + 1.0
            pressed = []
            while time.monotonic() < deadline and not pressed:
                pressed = dashboard.get_pressed()
                time.sleep(0.005)
            self.assertEqual(pressed, [pygame.K_s])
        finally:
            dashboard.close()


class DashboardControlLoopWiringTest(unittest.TestCase):
    def test_control_loop_forwards_recorder_and_arm_status(self) -> None:
        class FakeEnv:
            def get_obs(self):
                return {"sample": 1}

            def step(self, action):
                del action
                return {"sample": 2}

        class FakeAgent:
            def act(self, observation):
                del observation
                return np.zeros(1)

        class FakeKeyboard:
            def __init__(self):
                self._states = iter(("normal", "quit"))
                self.renders = []

            def update(self):
                return next(self._states)

            def render(self, observation, **status):
                self.renders.append((observation, status))

        class FakeRecorder:
            task_name = "dashboard wiring"

            def update(self, observation, action, keyboard_state=None):
                del observation, action
                return "quit" if keyboard_state == "quit" else None

            def get_dashboard_status(self):
                return {
                    "recorder_mode": "recording",
                    "episode_index": 7,
                    "completed_episodes": 6,
                }

            def close(self):
                pass

        class FakeSafetyController:
            mode = SimpleNamespace(value="paused")

            def filter_action(self, observation, action, **requests):
                del observation, requests
                return action

        keyboard = FakeKeyboard()
        run_control_loop(
            FakeEnv(),
            FakeAgent(),
            save_interface=FakeRecorder(),
            print_timing=False,
            keyboard_interface=keyboard,
            arm_safety_controller=FakeSafetyController(),
        )

        self.assertEqual(len(keyboard.renders), 2)
        _, status = keyboard.renders[-1]
        self.assertEqual(status["recorder_status"]["episode_index"], 7)
        self.assertEqual(status["arm_mode"], "paused")
        self.assertEqual(status["task_name"], "dashboard wiring")


if __name__ == "__main__":
    unittest.main()
