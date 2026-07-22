import pickle
import threading
from typing import Optional, Tuple

import numpy as np
import zmq

from gello.cameras.camera import CameraDriver

DEFAULT_CAMERA_PORT = 5000
DEFAULT_CAMERA_TIMEOUT_MS = 6000
CAMERA_ERROR_KEY = "__camera_error__"


class ZMQClientCamera(CameraDriver):
    """A class representing a ZMQ client for a leader robot."""

    def __init__(
        self,
        port: int = DEFAULT_CAMERA_PORT,
        host: str = "127.0.0.1",
        timeout_ms: int = DEFAULT_CAMERA_TIMEOUT_MS,
    ):
        if timeout_ms <= 0:
            raise ValueError("timeout_ms must be greater than zero")
        self._endpoint = f"tcp://{host}:{port}"
        self._context = zmq.Context()
        self._socket = self._context.socket(zmq.REQ)
        self._socket.setsockopt(zmq.LINGER, 0)
        self._socket.setsockopt(zmq.SNDTIMEO, timeout_ms)
        self._socket.setsockopt(zmq.RCVTIMEO, timeout_ms)
        self._socket.connect(self._endpoint)

    def read(
        self,
        img_size: Optional[Tuple[int, int]] = None,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Get the current state of the leader robot.

        Returns:
            T: The current state of the leader robot.
        """
        # pack the image_size and send it to the server
        send_message = pickle.dumps(img_size)
        try:
            self._socket.send(send_message)
            response = pickle.loads(self._socket.recv())
        except zmq.Again as exc:
            raise RuntimeError(
                f"相机服务请求超时 ({self._endpoint})；"
                "请检查对应相机进程是否存活且能正常取帧"
            ) from exc
        if isinstance(response, dict) and CAMERA_ERROR_KEY in response:
            raise RuntimeError(
                f"相机服务读取失败 ({self._endpoint}): "
                f"{response[CAMERA_ERROR_KEY]}"
            )
        return response

    def close(self) -> None:
        self._socket.close(0)
        self._context.term()


class ZMQServerCamera:
    def __init__(
        self,
        camera: CameraDriver,
        port: int = DEFAULT_CAMERA_PORT,
        host: str = "127.0.0.1",
    ):
        self._camera = camera
        self._context = zmq.Context()
        self._socket = self._context.socket(zmq.REP)
        self._socket.setsockopt(zmq.LINGER, 0)
        addr = f"tcp://{host}:{port}"
        debug_message = f"Camera Server Binding to {addr}, Camera: {camera}"
        print(debug_message)
        self._socket.bind(addr)
        self._stop_event = threading.Event()

    def serve(self) -> None:
        """Serve the leader robot state over ZMQ."""
        self._socket.setsockopt(zmq.RCVTIMEO, 1000)  # Set timeout to 1000 ms
        while not self._stop_event.is_set():
            try:
                message = self._socket.recv()
                img_size = pickle.loads(message)
                try:
                    response = self._camera.read(img_size)
                except Exception as exc:  # noqa: BLE001
                    error = f"{type(exc).__name__}: {exc}"
                    print(f"Camera read failed at {self._socket}: {error}")
                    response = {CAMERA_ERROR_KEY: error}
                self._socket.send(pickle.dumps(response))
            except zmq.Again:
                # No client request is normal while teleoperation is stopped.
                pass

    def stop(self) -> None:
        """Signal the server to stop serving."""
        self._stop_event.set()

    def close(self) -> None:
        self.stop()
        self._socket.close(0)
        self._context.term()
        close_camera = getattr(self._camera, "close", None)
        if close_camera is not None:
            close_camera()
