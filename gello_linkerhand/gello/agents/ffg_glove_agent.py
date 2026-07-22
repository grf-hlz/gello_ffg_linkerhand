"""FFG glove agent fed by the ROS 2 retargeting workspace.

``ros2_ffg_ws`` reads and calibrates the glove and publishes an O6 motor target.
The ROS bridge forwards that target as versioned JSON over ZMQ.  This module has
no ROS dependency and therefore remains safe to run in ``gello_ffg_linkerhand``.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Dict

import numpy as np
import zmq

from gello.agents.agent import Agent
from gello.hand_io import (
    DEFAULT_BRIDGE_HOST,
    DEFAULT_GLOVE_PORT,
    MSG_GLOVE_COMMAND,
    O6_NUM_DOFS,
    O6_SAFE_OPEN,
    coerce_vector,
    tcp_endpoint,
    validate_message,
)

UR_ARM_DOFS = 6


class FFGGloveAgent(Agent):
    """Receive retargeted right-hand O6 commands without blocking the arm loop."""

    def __init__(
        self,
        host: str = DEFAULT_BRIDGE_HOST,
        port: int = DEFAULT_GLOVE_PORT,
        stale_warn_sec: float = 1.0,
    ) -> None:
        if stale_warn_sec <= 0:
            raise ValueError("stale_warn_sec 必须大于 0")

        self._host = host
        self._port = int(port)
        self._stale_warn_sec = float(stale_warn_sec)
        self._lock = threading.Lock()
        self._latest = np.asarray(O6_SAFE_OPEN, dtype=np.float64)
        self._last_recv_monotonic = 0.0
        self._warned = False
        self._ready = threading.Event()
        self._running = True

        self._ctx = zmq.Context()
        self._socket = self._ctx.socket(zmq.SUB)
        self._socket.setsockopt(zmq.LINGER, 0)
        self._socket.setsockopt(zmq.CONFLATE, 1)
        self._socket.setsockopt(zmq.RCVTIMEO, 250)
        self._socket.setsockopt_string(zmq.SUBSCRIBE, "")
        endpoint = tcp_endpoint(host, self._port)
        self._socket.connect(endpoint)
        print(f"[FFGGloveAgent] 等待 ROS 2 手套桥接: {endpoint}")

        self._thread = threading.Thread(
            target=self._receive_loop,
            daemon=True,
            name="ffg-glove-zmq",
        )
        self._thread.start()

    def _receive_loop(self) -> None:
        while self._running:
            try:
                payload = self._socket.recv_json()
            except zmq.Again:
                continue
            except zmq.ZMQError as exc:
                if self._running:
                    print(f"[FFGGloveAgent] 接收异常: {exc}")
                continue

            try:
                message = validate_message(payload, MSG_GLOVE_COMMAND)
                command = np.asarray(
                    coerce_vector(
                        message["position"],
                        length=O6_NUM_DOFS,
                        label="FFG O6 command",
                        minimum=0.0,
                        maximum=255.0,
                    ),
                    dtype=np.float64,
                )
            except (KeyError, TypeError, ValueError) as exc:
                print(f"[FFGGloveAgent] 丢弃非法手套消息: {exc}")
                continue

            with self._lock:
                self._latest = command
                self._last_recv_monotonic = time.monotonic()
                self._warned = False
            self._ready.set()

    def is_ready(self) -> bool:
        return self._ready.is_set()

    def wait_until_ready(self, timeout: float) -> bool:
        return self._ready.wait(timeout=max(0.0, timeout))

    def age(self) -> float:
        with self._lock:
            last_recv = self._last_recv_monotonic
        return np.inf if last_recv == 0 else time.monotonic() - last_recv

    def act(self, obs: Dict[str, Any]) -> np.ndarray:
        del obs
        with self._lock:
            command = self._latest.copy()
            last_recv = self._last_recv_monotonic
            warned = self._warned

        if last_recv > 0 and time.monotonic() - last_recv > self._stale_warn_sec and not warned:
            print("[FFGGloveAgent] 手套数据超时；保持最后一个目标，停止产生新运动。")
            with self._lock:
                self._warned = True
        return command

    def close(self) -> None:
        self._running = False
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._socket.close(0)
        self._ctx.term()


class CombinedArmHandAgent(Agent):
    """Combine a six-DOF GELLO arm target and a six-DOF FFG hand target."""

    def __init__(self, arm_agent: Agent, hand_agent: Agent):
        self._arm = arm_agent
        self._hand = hand_agent

    def act(self, obs: Dict[str, Any]) -> np.ndarray:
        arm_action = np.asarray(self._arm.act(obs), dtype=np.float64).reshape(-1)
        hand_action = np.asarray(self._hand.act(obs), dtype=np.float64).reshape(-1)
        if arm_action.shape != (UR_ARM_DOFS,):
            raise ValueError(
                f"GELLO arm action 期望 {UR_ARM_DOFS} 维，收到 {arm_action.shape[0]} 维"
            )
        if hand_action.shape != (O6_NUM_DOFS,):
            raise ValueError(
                f"FFG hand action 期望 {O6_NUM_DOFS} 维，收到 {hand_action.shape[0]} 维"
            )
        return np.concatenate([arm_action, hand_action])

    def close(self) -> None:
        for agent in (self._arm, self._hand):
            close = getattr(agent, "close", None)
            if close is not None:
                try:
                    close()
                except Exception as exc:  # noqa: BLE001
                    print(f"[CombinedArmHandAgent] 关闭设备时出现警告: {exc}")


def main() -> None:
    agent = FFGGloveAgent()
    time.sleep(0.2)
    print("ready:", agent.is_ready(), "act:", agent.act({}))
    agent.close()


if __name__ == "__main__":
    main()
