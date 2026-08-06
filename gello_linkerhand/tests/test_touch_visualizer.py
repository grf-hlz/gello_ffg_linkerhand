import os
import signal
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from gello.utils.touch_visualizer import (
    TouchVisualizerProcess,
    build_ros2_child_env,
    resolve_ros2_hand_setup,
)


class TouchVisualizerEnvironmentTest(unittest.TestCase):
    def test_ros_child_env_removes_conda_and_keeps_desktop_and_dds(self) -> None:
        source = {
            "CONDA_PREFIX": "/opt/example-conda/envs/teleop",
            "CONDA_SHLVL": "1",
            "PYTHONPATH": "/opt/example-conda/python",
            "PATH": (
                "/opt/example-conda/envs/teleop/bin"
                f"{os.pathsep}/usr/bin"
            ),
            "LD_LIBRARY_PATH": (
                "/opt/example-conda/envs/teleop/lib"
                f"{os.pathsep}/usr/local/cuda/lib64"
            ),
            "DISPLAY": ":1",
            "ROS_DOMAIN_ID": "7",
        }

        result = build_ros2_child_env(source)

        self.assertNotIn("CONDA_PREFIX", result)
        self.assertNotIn("CONDA_SHLVL", result)
        self.assertNotIn("PYTHONPATH", result)
        self.assertEqual(result["PATH"], "/usr/bin")
        self.assertEqual(result["LD_LIBRARY_PATH"], "/usr/local/cuda/lib64")
        self.assertEqual(result["DISPLAY"], ":1")
        self.assertEqual(result["ROS_DOMAIN_ID"], "7")

    def test_explicit_setup_path_must_exist(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            setup_path = Path(directory) / "setup.bash"
            setup_path.touch()
            self.assertEqual(
                resolve_ros2_hand_setup(str(setup_path)),
                setup_path.resolve(),
            )
            with self.assertRaises(FileNotFoundError):
                resolve_ros2_hand_setup(str(Path(directory) / "missing.bash"))


class TouchVisualizerProcessTest(unittest.TestCase):
    @mock.patch("gello.utils.touch_visualizer.os.killpg")
    @mock.patch("gello.utils.touch_visualizer.time.sleep")
    @mock.patch("gello.utils.touch_visualizer.subprocess.Popen")
    def test_launches_read_only_pressure_diagram_and_stops_process_group(
        self,
        popen: mock.Mock,
        sleep: mock.Mock,
        killpg: mock.Mock,
    ) -> None:
        del sleep
        process = popen.return_value
        process.pid = 4321
        process.poll.return_value = None
        process.wait.return_value = 0

        with tempfile.TemporaryDirectory() as directory:
            setup_path = Path(directory) / "setup.bash"
            setup_path.touch()
            with mock.patch.dict(os.environ, {"DISPLAY": ":1"}, clear=True):
                visualizer = TouchVisualizerProcess(setup_path, "right")
                visualizer.start()
                self.assertTrue(visualizer.is_running)
                visualizer.close()

        command = popen.call_args.args[0]
        self.assertIn("pressure_diagram", command[4])
        self.assertIn("nice -n 5", command[4])
        self.assertEqual(command[-1], "right")
        self.assertTrue(popen.call_args.kwargs["start_new_session"])
        killpg.assert_called_once_with(4321, signal.SIGINT)

    def test_rejects_invalid_hand_type(self) -> None:
        with self.assertRaises(ValueError):
            TouchVisualizerProcess(Path("/tmp/setup.bash"), "center")


if __name__ == "__main__":
    unittest.main()
