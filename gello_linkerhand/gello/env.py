import time
from concurrent.futures import ThreadPoolExecutor
from typing import Any, Dict, Optional

import numpy as np

from gello.cameras.camera import CameraDriver
from gello.robots.robot import Robot


class Rate:
    def __init__(self, rate: float):
        self.last = time.time()
        self.rate = rate

    def sleep(self) -> None:
        while self.last + 1.0 / self.rate > time.time():
            time.sleep(0.0001)
        self.last = time.time()


class RobotEnv:
    def __init__(
        self,
        robot: Robot,
        control_rate_hz: float = 100.0,
        camera_dict: Optional[Dict[str, CameraDriver]] = None,
    ) -> None:
        self._robot = robot
        self._rate = Rate(control_rate_hz)
        self._camera_dict = {} if camera_dict is None else camera_dict
        # Each ZMQ camera owns an independent socket. Keep one long-lived,
        # single-thread executor per camera instead of creating threads for
        # every observation. This guarantees parallel reads across cameras
        # while preserving ZeroMQ socket thread affinity: a given camera
        # client is always used by the same worker.
        self._camera_executors = {
            name: ThreadPoolExecutor(
                max_workers=1,
                thread_name_prefix=f"gello-camera-{name}",
            )
            for name in self._camera_dict
        }
        self._closed = False

    def robot(self) -> Robot:
        """Get the robot object.

        Returns:
            robot: the robot object.
        """
        return self._robot

    def __len__(self):
        return 0

    def step(self, joints: np.ndarray) -> Dict[str, Any]:
        """Step the environment forward.

        Args:
            joints: joint angles command to step the environment with.

        Returns:
            obs: observation from the environment.
        """
        assert len(joints) == (
            self._robot.num_dofs()
        ), f"input:{len(joints)}, robot:{self._robot.num_dofs()}"
        assert self._robot.num_dofs() == len(joints)
        self._robot.command_joint_state(joints)
        self._rate.sleep()
        return self.get_obs()

    def get_obs(self) -> Dict[str, Any]:
        """Get observation from the environment.

        Returns:
            obs: observation from the environment.
        """
        if self._closed:
            raise RuntimeError("RobotEnv 已关闭，不能继续读取观测")

        observations = {}
        camera_futures = {
            name: self._camera_executors[name].submit(
                self._read_camera_snapshot,
                camera,
            )
            for name, camera in self._camera_dict.items()
        }

        # Overlap the follower request with both camera requests.  Previously
        # wrist, base, and robot were all read serially, so their latencies
        # accumulated in the control/recording loop.
        robot_obs = self._robot.get_observations()
        for name in self._camera_dict:
            image, depth, metadata = camera_futures[name].result()
            observations[f"{name}_rgb"] = image
            if depth is not None:
                observations[f"{name}_depth"] = depth
            if "frame_number" in metadata:
                observations[f"{name}_frame_number"] = int(
                    metadata["frame_number"]
                )
            if "server_sequence" in metadata:
                observations[f"{name}_server_sequence"] = int(
                    metadata["server_sequence"]
                )
            if "hardware_timestamp_ms" in metadata:
                observations[f"{name}_hardware_timestamp_ms"] = float(
                    metadata["hardware_timestamp_ms"]
                )
            if "capture_monotonic" in metadata:
                observations[f"{name}_capture_monotonic"] = float(
                    metadata["capture_monotonic"]
                )
            if "timestamp_domain" in metadata:
                observations[f"{name}_timestamp_domain"] = str(
                    metadata["timestamp_domain"]
                )

        assert "joint_positions" in robot_obs
        assert "joint_velocities" in robot_obs
        assert "ee_pos_quat" in robot_obs
        # 透传 follower 返回的全部字段（含 joint_positions/velocities/ee_pos_quat、
        # gripper_position，以及融合后新增的 hand_touch 等），不再写死固定键，
        # 这样灵巧手触觉等自定义观测能自动进入采集管线。
        observations.update(robot_obs)
        return observations

    @staticmethod
    def _read_camera_snapshot(
        camera: CameraDriver,
    ) -> tuple[np.ndarray, Optional[np.ndarray], Dict[str, Any]]:
        read_with_metadata = getattr(camera, "read_with_metadata", None)
        if callable(read_with_metadata):
            image, depth, metadata = read_with_metadata()
            return image, depth, dict(metadata)
        image, depth = camera.read()
        return image, depth, {}

    def close(self) -> None:
        """Stop camera read workers without taking ownership of clients."""

        if self._closed:
            return
        for executor in self._camera_executors.values():
            executor.shutdown(wait=True)
        self._closed = True


def main() -> None:
    pass


if __name__ == "__main__":
    main()
