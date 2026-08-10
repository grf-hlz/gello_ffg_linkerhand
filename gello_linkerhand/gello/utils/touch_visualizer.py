"""Legacy lifecycle helper for the read-only ROS 2 matrix-touch visualizer.

The formal teleoperation entry point now renders matrix touch inside the
unified Pygame dashboard and no longer imports or starts this helper.  It is
retained only for compatibility with standalone SDK diagnostics.  Such legacy
diagnostics run in their own process because the Conda teleoperation process
intentionally does not import ROS 2 Python packages.
"""

from __future__ import annotations

import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path
from typing import Mapping, Optional, TextIO


_ENV_KEYS_TO_REMOVE = {
    "AMENT_PREFIX_PATH",
    "COLCON_PREFIX_PATH",
    "CMAKE_PREFIX_PATH",
    "PYTHONHOME",
    "PYTHONPATH",
    "QT_PLUGIN_PATH",
    "QT_QPA_PLATFORM_PLUGIN_PATH",
    "QML2_IMPORT_PATH",
    "VIRTUAL_ENV",
}


def build_ros2_child_env(
    source: Optional[Mapping[str, str]] = None,
) -> dict[str, str]:
    """Return an environment that keeps desktop/DDS settings but removes Conda.

    ROS console scripts in ``ros2_hand_ws`` use the system Python.  Leaving an
    active Conda prefix in ``PATH`` or ``LD_LIBRARY_PATH`` can make those
    scripts import incompatible Qt or ROS libraries.
    """

    env = dict(os.environ if source is None else source)
    isolated_prefixes = {
        value.rstrip("/")
        for key, value in env.items()
        if (
            key == "VIRTUAL_ENV"
            or key == "CONDA_PREFIX"
            or key.startswith("CONDA_PREFIX_")
        )
        and value
    }

    for key in tuple(env):
        if (
            key in _ENV_KEYS_TO_REMOVE
            or key.startswith("CONDA")
            or key.startswith("_CE_")
        ):
            env.pop(key, None)

    for key in ("PATH", "LD_LIBRARY_PATH"):
        value = env.get(key)
        if not value or not isolated_prefixes:
            continue
        entries = [
            entry
            for entry in value.split(os.pathsep)
            if entry
            and not any(
                entry == prefix or entry.startswith(prefix + "/")
                for prefix in isolated_prefixes
            )
        ]
        if entries:
            env[key] = os.pathsep.join(entries)
        else:
            env.pop(key, None)

    return env


def resolve_ros2_hand_setup(explicit_path: Optional[str] = None) -> Path:
    """Resolve the ROS 2 hand workspace setup script without a fixed repo path."""

    if explicit_path:
        setup_path = Path(explicit_path).expanduser().resolve()
        if not setup_path.is_file():
            raise FileNotFoundError(f"ROS 2 setup 不存在: {setup_path}")
        return setup_path

    for parent in Path(__file__).resolve().parents:
        candidate = parent / "ros2_hand_ws" / "install" / "setup.bash"
        if candidate.is_file():
            return candidate

    raise FileNotFoundError(
        "未找到 ros2_hand_ws/install/setup.bash；请先编译 ros2_hand_ws，"
        "或用 --touch-visualizer-setup 指定路径"
    )


class TouchVisualizerProcess:
    """Own a read-only ``pressure_diagram`` process and its descendants."""

    def __init__(self, setup_path: Path, hand_type: str = "right") -> None:
        normalized_hand_type = hand_type.lower()
        if normalized_hand_type not in {"left", "right"}:
            raise ValueError("hand_type 必须是 left 或 right")

        self.setup_path = Path(setup_path).resolve()
        self.hand_type = normalized_hand_type
        self._process: Optional[subprocess.Popen[str]] = None
        self._output: Optional[TextIO] = None

    @property
    def pid(self) -> Optional[int]:
        return None if self._process is None else self._process.pid

    @property
    def is_running(self) -> bool:
        return self._process is not None and self._process.poll() is None

    def start(self, startup_grace_seconds: float = 1.0) -> None:
        if self._process is not None:
            raise RuntimeError("触觉可视化进程已经启动")
        if not self.setup_path.is_file():
            raise FileNotFoundError(f"ROS 2 setup 不存在: {self.setup_path}")

        child_env = build_ros2_child_env()
        has_desktop = bool(
            child_env.get("DISPLAY") or child_env.get("WAYLAND_DISPLAY")
        )
        qt_platform = child_env.get("QT_QPA_PLATFORM", "").lower()
        if not has_desktop and qt_platform not in {"minimal", "offscreen"}:
            raise RuntimeError(
                "未检测到 DISPLAY 或 WAYLAND_DISPLAY，当前会话无法显示 Qt 窗口"
            )

        command = [
            "/bin/bash",
            "--noprofile",
            "--norc",
            "-c",
            (
                'source "$1" && exec nice -n 5 ros2 launch pressure_diagram '
                'pressure_diagram.launch.py hand_type:="$2"'
            ),
            "gello-touch-visualizer",
            str(self.setup_path),
            self.hand_type,
        ]
        self._output = tempfile.TemporaryFile(mode="w+t", encoding="utf-8")
        try:
            self._process = subprocess.Popen(
                command,
                env=child_env,
                stdout=self._output,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                text=True,
            )
        except Exception:
            self._close_output()
            raise

        time.sleep(max(0.0, startup_grace_seconds))
        if self._process.poll() is not None:
            return_code = self._process.returncode
            details = self._output_tail()
            self._process = None
            self._close_output()
            message = f"pressure_diagram 提前退出（code={return_code}）"
            if details:
                message += f": {details}"
            raise RuntimeError(message)

    def close(self, shutdown_timeout_seconds: float = 5.0) -> None:
        process = self._process
        if process is None:
            self._close_output()
            return

        try:
            if process.poll() is None:
                self._signal_process_group(signal.SIGINT)
                try:
                    process.wait(timeout=max(0.1, shutdown_timeout_seconds))
                except subprocess.TimeoutExpired:
                    self._signal_process_group(signal.SIGTERM)
                    try:
                        process.wait(timeout=2.0)
                    except subprocess.TimeoutExpired:
                        self._signal_process_group(signal.SIGKILL)
                        process.wait(timeout=1.0)
        finally:
            self._process = None
            self._close_output()

    def _signal_process_group(self, sig: signal.Signals) -> None:
        if self._process is None:
            return
        try:
            os.killpg(self._process.pid, sig)
        except (ProcessLookupError, PermissionError):
            pass

    def _output_tail(self, max_lines: int = 8) -> str:
        if self._output is None:
            return ""
        try:
            self._output.flush()
            self._output.seek(0)
            lines = [line.strip() for line in self._output if line.strip()]
        except (OSError, ValueError):
            return ""
        return " | ".join(lines[-max_lines:])

    def _close_output(self) -> None:
        if self._output is not None:
            self._output.close()
            self._output = None

    def __enter__(self) -> "TouchVisualizerProcess":
        self.start()
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        del exc_type, exc_value, traceback
        self.close()
