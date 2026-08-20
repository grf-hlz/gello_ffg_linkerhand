import tempfile
import unittest
from pathlib import Path

import numpy as np
from lerobot.datasets.lerobot_dataset import LeRobotDataset

from gello.hand_io import TOUCH_SHAPE
from gello.utils.control_utils import IMAGE_SHAPE, LeRobotSaveInterface


class _FakeKeyboard:
    def update(self):
        return "normal"

    def close(self):
        pass


class LeRobotAppendTest(unittest.TestCase):
    def _observation(self):
        return {
            "joint_positions": np.r_[
                np.zeros(6, dtype=np.float32),
                np.full(6, 128, dtype=np.float32),
            ],
            "wrist_rgb": np.zeros(IMAGE_SHAPE, dtype=np.uint8),
            "base_rgb": np.zeros(IMAGE_SHAPE, dtype=np.uint8),
            "hand_touch": np.zeros(TOUCH_SHAPE, dtype=np.float32),
            "hand_bridge_ready": np.ones(1, dtype=np.float32),
            "hand_touch_ready": np.ones(1, dtype=np.float32),
        }

    def _record_one_episode(
        self,
        interface: LeRobotSaveInterface,
        action: np.ndarray,
    ) -> None:
        interface.update(
            self._observation(),
            action,
            keyboard_state="start",
        )
        interface.update(
            self._observation(),
            action,
            keyboard_state="normal",
        )
        interface.update(
            self._observation(),
            action,
            keyboard_state="keep_episode",
        )

    def test_batch_merge_and_restart_append_in_same_directory(self) -> None:
        action = np.r_[
            np.zeros(6, dtype=np.float32),
            np.full(6, 128, dtype=np.float32),
        ]
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "dataset"
            interface = LeRobotSaveInterface(
                repo_id="local/append_resume_test",
                fps=30,
                task_name="append test",
                kb_interface=_FakeKeyboard(),
                dataset_root=root,
            )
            try:
                self.assertIsNotNone(interface.dataset.image_writer)
                self.assertEqual(interface.dataset.image_writer.num_threads, 8)
                self._record_one_episode(interface, action)
                self._record_one_episode(interface, action)
                self.assertEqual(interface.dataset.num_episodes, 2)
                self.assertIsNotNone(interface.dataset.writer)
                self.assertEqual(
                    len(interface.dataset.meta.metadata_buffer),
                    2,
                )
                self.assertEqual(
                    interface.update(
                        self._observation(),
                        action,
                        keyboard_state="quit",
                    ),
                    "quit",
                )
                self.assertTrue(interface._closed)
                self.assertIsNone(interface.dataset.image_writer)
            finally:
                interface.close()

            first_batch = LeRobotDataset(
                "local/append_resume_test",
                root=root,
            )
            self.assertEqual(first_batch.num_episodes, 2)
            self.assertEqual(first_batch.num_frames, 2)
            first_episodes = first_batch.meta.episodes
            self.assertEqual(
                (
                    first_episodes[0]["data/chunk_index"],
                    first_episodes[0]["data/file_index"],
                ),
                (
                    first_episodes[1]["data/chunk_index"],
                    first_episodes[1]["data/file_index"],
                ),
            )
            for video_key in first_batch.meta.video_keys:
                self.assertEqual(
                    (
                        first_episodes[0][f"videos/{video_key}/chunk_index"],
                        first_episodes[0][f"videos/{video_key}/file_index"],
                    ),
                    (
                        first_episodes[1][f"videos/{video_key}/chunk_index"],
                        first_episodes[1][f"videos/{video_key}/file_index"],
                    ),
                )
                self.assertEqual(
                    len(list((root / "videos" / video_key).rglob("*.mp4"))),
                    1,
                )
            self.assertEqual(len(list((root / "data").rglob("*.parquet"))), 1)

            # A later process with the same repo_id must append to the same
            # dataset root. LeRobot v3 starts a new physical file for this new
            # finalized batch so it never overwrites the previous batch.
            resumed = LeRobotSaveInterface(
                repo_id="local/append_resume_test",
                fps=30,
                task_name="append test",
                kb_interface=_FakeKeyboard(),
                dataset_root=root,
            )
            try:
                self._record_one_episode(resumed, action)
            finally:
                resumed.close()

            final_reload = LeRobotDataset(
                "local/append_resume_test",
                root=root,
            )
            self.assertEqual(final_reload.num_episodes, 3)
            self.assertEqual(final_reload.num_frames, 3)
            final_episodes = final_reload.meta.episodes
            self.assertNotEqual(
                (
                    final_episodes[1]["data/chunk_index"],
                    final_episodes[1]["data/file_index"],
                ),
                (
                    final_episodes[2]["data/chunk_index"],
                    final_episodes[2]["data/file_index"],
                ),
            )
            self.assertEqual(len(list((root / "data").rglob("*.parquet"))), 2)
            for video_key in final_reload.meta.video_keys:
                self.assertNotEqual(
                    (
                        final_episodes[1][f"videos/{video_key}/chunk_index"],
                        final_episodes[1][f"videos/{video_key}/file_index"],
                    ),
                    (
                        final_episodes[2][f"videos/{video_key}/chunk_index"],
                        final_episodes[2][f"videos/{video_key}/file_index"],
                    ),
                )
                self.assertEqual(
                    len(list((root / "videos" / video_key).rglob("*.mp4"))),
                    2,
                )
            np.testing.assert_allclose(
                final_reload.hf_dataset[2]["action"].numpy(),
                action,
            )

    def test_zero_episode_interruption_is_recovered_in_same_directory(
        self,
    ) -> None:
        action = np.r_[
            np.zeros(6, dtype=np.float32),
            np.full(6, 128, dtype=np.float32),
        ]
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "dataset"
            interrupted = LeRobotSaveInterface(
                repo_id="local/zero_episode_resume_test",
                kb_interface=_FakeKeyboard(),
                dataset_root=root,
            )
            interrupted.update(
                self._observation(),
                action,
                keyboard_state="start",
            )
            interrupted.close()

            resumed = LeRobotSaveInterface(
                repo_id="local/zero_episode_resume_test",
                kb_interface=_FakeKeyboard(),
                dataset_root=root,
            )
            try:
                self.assertTrue((root / "meta" / "info.json").is_file())
                self.assertEqual(
                    list(root.parent.glob("dataset.incomplete-*")),
                    [],
                )

                resumed.update(
                    self._observation(),
                    action,
                    keyboard_state="start",
                )
                resumed.update(
                    self._observation(),
                    action,
                    keyboard_state="normal",
                )
                resumed.update(
                    self._observation(),
                    action,
                    keyboard_state="keep_episode",
                )
            finally:
                resumed.close()

            reloaded = LeRobotDataset(
                "local/zero_episode_resume_test",
                root=root,
            )
            self.assertEqual(reloaded.num_episodes, 1)
            self.assertEqual(reloaded.num_frames, 1)

    def test_same_repo_id_rejects_concurrent_recorders(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "dataset"
            first = LeRobotSaveInterface(
                repo_id="local/concurrent_writer_test",
                kb_interface=_FakeKeyboard(),
                dataset_root=root,
            )
            try:
                with self.assertRaisesRegex(
                    RuntimeError,
                    "另一个采集进程",
                ):
                    LeRobotSaveInterface(
                        repo_id="local/concurrent_writer_test",
                        kb_interface=_FakeKeyboard(),
                        dataset_root=root,
                    )
            finally:
                first.close()

    def test_delete_pending_episode_preserves_completed_history(self) -> None:
        action = np.r_[
            np.zeros(6, dtype=np.float32),
            np.full(6, 128, dtype=np.float32),
        ]
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "dataset"
            interface = LeRobotSaveInterface(
                repo_id="local/delete_pending_test",
                kb_interface=_FakeKeyboard(),
                dataset_root=root,
            )
            try:
                self._record_one_episode(interface, action)
                self.assertEqual(interface.dataset.num_episodes, 1)

                interface.update(
                    self._observation(),
                    action,
                    keyboard_state="start",
                )
                interface.update(
                    self._observation(),
                    action,
                    keyboard_state="normal",
                )
                self.assertTrue(interface._episode_pending_decision)
                self.assertEqual(interface.dataset.episode_buffer["size"], 1)
                interface.dataset._wait_image_writer()
                pending_episode_index = interface.dataset.episode_buffer[
                    "episode_index"
                ]
                video_image_dirs = [
                    interface.dataset._get_image_file_dir(
                        pending_episode_index,
                        video_key,
                    )
                    for video_key in interface.dataset.meta.video_keys
                ]
                self.assertTrue(
                    all(image_dir.is_dir() for image_dir in video_image_dirs)
                )

                interface.update(
                    self._observation(),
                    action,
                    keyboard_state="delete_episode",
                )
                self.assertFalse(interface._episode_pending_decision)
                self.assertEqual(interface.dataset.episode_buffer["size"], 0)
                self.assertEqual(interface.dataset.num_episodes, 1)
                self.assertTrue(
                    all(not image_dir.exists() for image_dir in video_image_dirs)
                )
            finally:
                interface.close()

            reloaded = LeRobotDataset(
                "local/delete_pending_test",
                root=root,
            )
            self.assertEqual(reloaded.num_episodes, 1)
            self.assertEqual(reloaded.num_frames, 1)


if __name__ == "__main__":
    unittest.main()
