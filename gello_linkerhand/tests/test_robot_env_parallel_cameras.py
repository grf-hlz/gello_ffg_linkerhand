import threading
import unittest

import numpy as np

from gello.env import RobotEnv


class _FakeRobot:
    def get_observations(self):
        return {
            "joint_positions": np.zeros(1),
            "joint_velocities": np.zeros(1),
            "ee_pos_quat": np.zeros(7),
        }


class _BarrierCamera:
    def __init__(self, barrier: threading.Barrier, value: int):
        self._barrier = barrier
        self._value = value

    def read(self):
        # A serial implementation cannot satisfy this barrier and fails the
        # test; parallel camera workers reach it together.
        self._barrier.wait(timeout=1.0)
        rgb = np.full((2, 3, 3), self._value, dtype=np.uint8)
        depth = np.full((2, 3), self._value, dtype=np.uint16)
        return rgb, depth


class _MetadataCamera:
    def read_with_metadata(self):
        return (
            np.ones((2, 3, 3), dtype=np.uint8),
            None,
            {
                "frame_number": 17,
                "server_sequence": 23,
                "hardware_timestamp_ms": 1234.5,
                "capture_monotonic": 9.25,
                "timestamp_domain": "hardware_clock",
            },
        )


class RobotEnvParallelCameraTest(unittest.TestCase):
    def test_camera_reads_run_in_parallel_and_close_is_idempotent(self):
        barrier = threading.Barrier(2)
        env = RobotEnv(
            _FakeRobot(),
            camera_dict={
                "wrist": _BarrierCamera(barrier, 1),
                "base": _BarrierCamera(barrier, 2),
            },
        )
        try:
            obs = env.get_obs()
            self.assertEqual(int(obs["wrist_rgb"][0, 0, 0]), 1)
            self.assertEqual(int(obs["base_rgb"][0, 0, 0]), 2)
            self.assertEqual(int(obs["wrist_depth"][0, 0]), 1)
            self.assertEqual(int(obs["base_depth"][0, 0]), 2)
        finally:
            env.close()
            env.close()

    def test_rgb_only_metadata_is_exposed_without_depth_key(self):
        env = RobotEnv(
            _FakeRobot(),
            camera_dict={"wrist": _MetadataCamera()},
        )
        try:
            obs = env.get_obs()
            self.assertIn("wrist_rgb", obs)
            self.assertNotIn("wrist_depth", obs)
            self.assertEqual(obs["wrist_frame_number"], 17)
            self.assertEqual(obs["wrist_server_sequence"], 23)
            self.assertEqual(obs["wrist_hardware_timestamp_ms"], 1234.5)
            self.assertEqual(obs["wrist_capture_monotonic"], 9.25)
            self.assertEqual(obs["wrist_timestamp_domain"], "hardware_clock")
        finally:
            env.close()


if __name__ == "__main__":
    unittest.main()
