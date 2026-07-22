"""Linker Hand O6 follower backed by the ROS 2 hand workspace.

This wrapper intentionally contains no CAN or ROS dependency.  ``ros2_hand_ws``
is the only process allowed to own the CAN interface.  A standalone bidirectional
bridge translates between ROS topics and three small JSON-over-ZMQ streams:

* hand command: Conda -> ROS 2
* actual hand state/touch: ROS 2 -> Conda
* glove target: ROS 2 -> Conda (consumed by :class:`FFGGloveAgent`)

The command and telemetry loops run in background threads so UR RTDE control is
not blocked by the lower-rate hand transport.
"""

from __future__ import annotations

import threading
import time
from typing import Dict

import numpy as np
import zmq

from gello.hand_io import (
    DEFAULT_BRIDGE_HOST,
    DEFAULT_HAND_COMMAND_PORT,
    DEFAULT_HAND_TELEMETRY_PORT,
    MSG_HAND_COMMAND,
    MSG_HAND_TELEMETRY,
    O6_NUM_DOFS,
    O6_SAFE_OPEN,
    TOUCH_DIM,
    TOUCH_SHAPE,
    TOUCH_SOURCE_MATRIX,
    coerce_matrix_touch,
    coerce_vector,
    make_message,
    tcp_endpoint,
    validate_message,
)
from gello.robots.robot import Robot


class LinkerHandRobot(Robot):
    """Expose the ROS 2 controlled O6 as a six-DOF gello ``Robot``.

    Joint position commands and observations use the raw O6 motor range 0..255
    in this order: thumb flexion, thumb ab/ad, index, middle, ring and little
    finger flexion.  Touch is the raw ``get_matrix_touch`` tensor with shape
    ``(5, 10, 4)`` in thumb/index/middle/ring/little order.
    """

    def __init__(
        self,
        bridge_host: str = DEFAULT_BRIDGE_HOST,
        telemetry_port: int = DEFAULT_HAND_TELEMETRY_PORT,
        command_port: int = DEFAULT_HAND_COMMAND_PORT,
        control_hz: float = 30.0,
        state_timeout: float = 1.0,
        collect_touch: bool = True,
        mock: bool = False,
    ) -> None:
        if control_hz <= 0:
            raise ValueError("control_hz 必须大于 0")
        if state_timeout <= 0:
            raise ValueError("state_timeout 必须大于 0")

        self._bridge_host = bridge_host
        self._telemetry_port = int(telemetry_port)
        self._command_port = int(command_port)
        self._control_hz = float(control_hz)
        self._state_timeout = float(state_timeout)
        self._collect_touch = collect_touch
        self._mock = mock

        self._lock = threading.Lock()
        self._target = np.asarray(O6_SAFE_OPEN, dtype=np.float64)
        self._cur_state = np.asarray(O6_SAFE_OPEN, dtype=np.float64)
        self._cur_velocity = np.zeros(O6_NUM_DOFS, dtype=np.float64)
        self._cur_touch = np.zeros(TOUCH_SHAPE, dtype=np.float64)
        self._touch_source = "none"
        self._has_target = False
        self._last_state_monotonic = 0.0
        self._last_touch_monotonic = 0.0
        self._last_touch_source_time = 0.0
        self._sequence = 0
        self._running = True
        self._stale_warning_issued = False
        self._touch_stale_warning_issued = False

        self._ctx: zmq.Context | None = None
        self._command_socket: zmq.Socket | None = None
        self._telemetry_socket: zmq.Socket | None = None

        if self._mock:
            print("[LinkerHandRobot] mock 模式：不连接 ROS 2 手桥接")
        else:
            self._setup_zmq()

        self._control_thread = threading.Thread(
            target=self._control_loop,
            daemon=True,
            name="linkerhand-zmq-command",
        )
        self._control_thread.start()

        self._telemetry_thread: threading.Thread | None = None
        if not self._mock:
            self._telemetry_thread = threading.Thread(
                target=self._telemetry_loop,
                daemon=True,
                name="linkerhand-zmq-telemetry",
            )
            self._telemetry_thread.start()

    def _setup_zmq(self) -> None:
        self._ctx = zmq.Context()

        self._command_socket = self._ctx.socket(zmq.PUB)
        self._command_socket.setsockopt(zmq.LINGER, 0)
        self._command_socket.setsockopt(zmq.SNDHWM, 1)
        command_endpoint = tcp_endpoint(self._bridge_host, self._command_port)
        self._command_socket.connect(command_endpoint)

        self._telemetry_socket = self._ctx.socket(zmq.SUB)
        self._telemetry_socket.setsockopt(zmq.LINGER, 0)
        self._telemetry_socket.setsockopt(zmq.CONFLATE, 1)
        self._telemetry_socket.setsockopt(zmq.RCVTIMEO, 250)
        self._telemetry_socket.setsockopt_string(zmq.SUBSCRIBE, "")
        telemetry_endpoint = tcp_endpoint(self._bridge_host, self._telemetry_port)
        self._telemetry_socket.connect(telemetry_endpoint)

        print(
            "[LinkerHandRobot] ROS 2 桥接已配置: "
            f"command={command_endpoint}, telemetry={telemetry_endpoint}"
        )

    def _control_loop(self) -> None:
        period = 1.0 / self._control_hz
        while self._running:
            started = time.monotonic()
            with self._lock:
                target = self._target.copy()
                has_target = self._has_target
                self._sequence += 1
                sequence = self._sequence

            if has_target:
                if self._mock:
                    with self._lock:
                        self._cur_state = target
                        self._cur_velocity = np.zeros(O6_NUM_DOFS, dtype=np.float64)
                        self._last_state_monotonic = time.monotonic()
                elif self._command_socket is not None:
                    payload = make_message(
                        MSG_HAND_COMMAND,
                        sequence,
                        time.time(),
                        position=target.tolist(),
                    )
                    try:
                        self._command_socket.send_json(payload, flags=zmq.NOBLOCK)
                    except zmq.Again:
                        # HWM=1 intentionally drops an old command rather than
                        # accumulating latency; the next cycle sends the latest.
                        pass
                    except zmq.ZMQError as exc:
                        if self._running:
                            print(f"[LinkerHandRobot] 命令发送异常: {exc}")

            remaining = period - (time.monotonic() - started)
            if remaining > 0:
                time.sleep(remaining)

    def _telemetry_loop(self) -> None:
        assert self._telemetry_socket is not None
        while self._running:
            try:
                payload = self._telemetry_socket.recv_json()
            except zmq.Again:
                continue
            except zmq.ZMQError as exc:
                if self._running:
                    print(f"[LinkerHandRobot] 遥测接收异常: {exc}")
                continue

            try:
                message = validate_message(payload, MSG_HAND_TELEMETRY)
                position = np.asarray(
                    coerce_vector(
                        message["position"],
                        length=O6_NUM_DOFS,
                        label="hand telemetry position",
                        minimum=0.0,
                        maximum=255.0,
                    ),
                    dtype=np.float64,
                )
                velocity_values = message.get("velocity", [0.0] * O6_NUM_DOFS)
                velocity = np.asarray(
                    coerce_vector(
                        velocity_values,
                        length=O6_NUM_DOFS,
                        label="hand telemetry velocity",
                    ),
                    dtype=np.float64,
                )
                touch = np.asarray(
                    coerce_matrix_touch(
                        message.get("touch", [0.0] * TOUCH_DIM),
                        message.get("touch_shape", []),
                    ),
                    dtype=np.float64,
                ).reshape(TOUCH_SHAPE)
                touch_source = str(message.get("touch_source", "none"))
                touch_source_time = float(message.get("touch_source_time", 0.0))
                if not np.isfinite(touch_source_time) or touch_source_time < 0:
                    raise ValueError(
                        f"hand telemetry touch_source_time 非法: {touch_source_time}"
                    )
            except (KeyError, TypeError, ValueError) as exc:
                print(f"[LinkerHandRobot] 丢弃非法遥测消息: {exc}")
                continue

            now = time.monotonic()
            with self._lock:
                self._cur_state = position
                self._cur_velocity = velocity
                self._last_state_monotonic = now
                self._stale_warning_issued = False
                if (
                    self._collect_touch
                    and touch_source == TOUCH_SOURCE_MATRIX
                    and touch_source_time > self._last_touch_source_time
                ):
                    self._cur_touch = touch
                    self._touch_source = touch_source
                    self._last_touch_monotonic = now
                    self._last_touch_source_time = touch_source_time
                    self._touch_stale_warning_issued = False

    def num_dofs(self) -> int:
        return O6_NUM_DOFS

    def get_joint_state(self) -> np.ndarray:
        with self._lock:
            return self._cur_state.copy()

    def get_touch_state(self) -> np.ndarray:
        with self._lock:
            return self._cur_touch.copy()

    def command_joint_state(self, joint_state: np.ndarray) -> None:
        values = np.asarray(joint_state, dtype=np.float64).reshape(-1)
        target = np.asarray(
            coerce_vector(
                values.tolist(),
                length=O6_NUM_DOFS,
                label="O6 command",
                minimum=0.0,
                maximum=255.0,
                clip=True,
            ),
            dtype=np.float64,
        )
        with self._lock:
            self._target = target
            self._has_target = True

    def bridge_ready(self) -> bool:
        with self._lock:
            last_state = self._last_state_monotonic
        return last_state > 0 and (time.monotonic() - last_state) <= self._state_timeout

    def touch_ready(self) -> bool:
        """Return whether a fresh O6 matrix-touch sample is available."""

        if not self._collect_touch:
            return True
        with self._lock:
            last_touch = self._last_touch_monotonic
            touch_source = self._touch_source
        return (
            touch_source == TOUCH_SOURCE_MATRIX
            and last_touch > 0
            and (time.monotonic() - last_touch) <= self._state_timeout
        )

    def get_observations(self) -> Dict[str, np.ndarray]:
        now = time.monotonic()
        with self._lock:
            state = self._cur_state.copy()
            velocity = self._cur_velocity.copy()
            touch = self._cur_touch.copy()
            touch_source = self._touch_source
            last_state = self._last_state_monotonic
            last_touch = self._last_touch_monotonic

        state_age = np.inf if last_state == 0 else now - last_state
        touch_age = np.inf if last_touch == 0 else now - last_touch
        ready = state_age <= self._state_timeout
        touch_ready = (
            not self._collect_touch
            or (
                touch_source == TOUCH_SOURCE_MATRIX
                and touch_age <= self._state_timeout
            )
        )
        if not ready and last_state > 0 and not self._stale_warning_issued:
            print(
                f"[LinkerHandRobot] 手状态已超时 ({state_age:.2f}s)，"
                "请检查 ros2_hand_ws 与 ros2_hand_bridge.py"
            )
            self._stale_warning_issued = True
        if (
            self._collect_touch
            and not touch_ready
            and last_touch > 0
            and not self._touch_stale_warning_issued
        ):
            print(
                f"[LinkerHandRobot] matrix_touch 触觉已超时 ({touch_age:.2f}s)，"
                "采集接口将拒绝写入当前 Episode"
            )
            self._touch_stale_warning_issued = True

        touch_source_codes = {"none": 0.0, TOUCH_SOURCE_MATRIX: 1.0}
        return {
            "hand_joint_positions": state,
            "hand_joint_velocities": velocity,
            "hand_touch": touch,
            "hand_bridge_ready": np.asarray([float(ready)], dtype=np.float64),
            "hand_touch_ready": np.asarray(
                [float(touch_ready)], dtype=np.float64
            ),
            "hand_state_age": np.asarray([state_age], dtype=np.float64),
            "hand_touch_age": np.asarray([touch_age], dtype=np.float64),
            "hand_touch_source": np.asarray(
                [touch_source_codes.get(touch_source, -1.0)], dtype=np.float64
            ),
        }

    def close(self) -> None:
        self._running = False
        for thread in (self._control_thread, self._telemetry_thread):
            if thread is not None and thread.is_alive():
                thread.join(timeout=1.0)

        for socket in (self._command_socket, self._telemetry_socket):
            if socket is not None:
                socket.close(0)
        if self._ctx is not None:
            self._ctx.term()


def main() -> None:
    """Run a hardware-free interface smoke test."""

    hand = LinkerHandRobot(mock=True)
    hand.command_joint_state(np.asarray([200, 70, 10, 20, 30, 40]))
    time.sleep(0.05)
    print("num_dofs:", hand.num_dofs())
    print("observations:", hand.get_observations())
    hand.close()


if __name__ == "__main__":
    main()
