import pickle
import threading
import time
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import numpy as np
import zmq

from gello.cameras.camera import CameraDriver

DEFAULT_CAMERA_PORT = 5000
DEFAULT_CAMERA_TIMEOUT_MS = 6000
DEFAULT_CAMERA_SERVER_POLL_MS = 250
CAMERA_ERROR_KEY = "__camera_error__"
CAMERA_PROTOCOL_KEY = "__camera_protocol__"
CAMERA_PROTOCOL_VERSION = 2
CAMERA_UNCHANGED_KEY = "unchanged"


def _protocol_mismatch_message(endpoint: str, error: Any) -> Optional[str]:
    """Translate the characteristic legacy-server failure into a fix."""

    error_text = str(error)
    legacy_resize_error = (
        "OpenCV" in error_text
        and "resize" in error_text
        and ("dsize" in error_text or "sequence protocol" in error_text)
    )
    if not legacy_resize_error:
        return None

    project_root = Path(__file__).resolve().parents[2]
    launcher = project_root / "experiments" / "launch_camera_nodes.py"
    return (
        f"相机服务协议不兼容 ({endpoint})：当前主控使用 v"
        f"{CAMERA_PROTOCOL_VERSION} 请求，但 5000/5001 端口仍是旧版服务；"
        "旧服务把协议字典误当成了 cv2.resize 的 dsize。请先停止 Terminal 6，"
        "再停止所有旧相机服务，然后运行：\n"
        f"  conda activate gello_ffg_linkerhand\n  python {launcher}\n"
        "看到 camera protocol v2 和两条 Camera background capture started 后，"
        "再启动 Terminal 6。"
    )


class ZMQClientCamera(CameraDriver):
    """Read camera snapshots while retaining v2 frame identity metadata."""

    def __init__(
        self,
        port: int = DEFAULT_CAMERA_PORT,
        host: str = "127.0.0.1",
        timeout_ms: int = DEFAULT_CAMERA_TIMEOUT_MS,
        include_depth: bool = True,
        wait_for_new_frame: bool = True,
    ):
        if timeout_ms <= 0:
            raise ValueError("timeout_ms must be greater than zero")
        self._endpoint = f"tcp://{host}:{port}"
        self._include_depth = bool(include_depth)
        self._wait_for_new_frame = bool(wait_for_new_frame)
        self._context = zmq.Context()
        self._socket = self._context.socket(zmq.REQ)
        self._socket.setsockopt(zmq.LINGER, 0)
        self._socket.setsockopt(zmq.SNDTIMEO, timeout_ms)
        self._socket.setsockopt(zmq.RCVTIMEO, timeout_ms)
        self._socket.connect(self._endpoint)
        self._last_server_sequence: Optional[int] = None
        self._cached_image: Optional[np.ndarray] = None
        self._cached_depth: Optional[np.ndarray] = None
        self._cached_metadata: Optional[Dict[str, Any]] = None
        self._cached_img_size: Optional[Tuple[int, int]] = None

    def _request(self, img_size: Optional[Tuple[int, int]]) -> Any:
        after_server_sequence = (
            self._last_server_sequence
            if img_size == self._cached_img_size
            else None
        )
        request = {
            CAMERA_PROTOCOL_KEY: CAMERA_PROTOCOL_VERSION,
            "img_size": img_size,
            "include_depth": self._include_depth,
            "wait_for_new_frame": self._wait_for_new_frame,
            "after_server_sequence": after_server_sequence,
        }
        try:
            self._socket.send(
                pickle.dumps(request, protocol=pickle.HIGHEST_PROTOCOL)
            )
            return pickle.loads(self._socket.recv())
        except zmq.Again as exc:
            raise RuntimeError(
                f"相机服务请求超时 ({self._endpoint})；"
                "请检查对应相机进程是否存活且能正常取帧"
            ) from exc

    def read_with_metadata(
        self,
        img_size: Optional[Tuple[int, int]] = None,
    ) -> Tuple[np.ndarray, Optional[np.ndarray], Dict[str, Any]]:
        """Return RGB, optional depth, and source-frame metadata."""

        response = self._request(img_size)
        if isinstance(response, dict) and CAMERA_ERROR_KEY in response:
            mismatch_message = _protocol_mismatch_message(
                self._endpoint,
                response[CAMERA_ERROR_KEY],
            )
            if mismatch_message is not None:
                raise RuntimeError(mismatch_message)
            raise RuntimeError(
                f"相机服务读取失败 ({self._endpoint}): "
                f"{response[CAMERA_ERROR_KEY]}"
            )

        # A tuple response keeps this client usable with a legacy server that
        # happens to ignore the v2 request envelope. It cannot expose hardware
        # metadata, so a local monotonically increasing identity is supplied.
        if isinstance(response, tuple) and len(response) == 2:
            image, depth = response
            fallback_sequence = (
                0
                if self._last_server_sequence is None
                else self._last_server_sequence + 1
            )
            metadata = {
                "server_sequence": fallback_sequence,
                "frame_number": fallback_sequence,
                "capture_monotonic": time.monotonic(),
                "metadata_source": "legacy_client_fallback",
            }
        elif (
            isinstance(response, dict)
            and response.get(CAMERA_PROTOCOL_KEY) == CAMERA_PROTOCOL_VERSION
        ):
            if bool(response.get(CAMERA_UNCHANGED_KEY, False)):
                if self._cached_image is None or self._cached_metadata is None:
                    raise RuntimeError(
                        f"相机服务 {self._endpoint} 返回未变化帧，"
                        "但客户端尚无可复用缓存"
                    )
                return (
                    self._cached_image,
                    self._cached_depth,
                    dict(self._cached_metadata),
                )
            if "image" not in response or "metadata" not in response:
                raise RuntimeError(
                    f"相机服务 {self._endpoint} 返回不完整的 v2 响应"
                )
            image = response["image"]
            depth = response.get("depth")
            metadata = dict(response["metadata"])
        else:
            raise RuntimeError(
                f"相机服务 {self._endpoint} 返回未知协议响应: "
                f"{type(response).__name__}"
            )

        image = np.asarray(image)
        if depth is not None:
            depth = np.asarray(depth)
        try:
            server_sequence = int(metadata["server_sequence"])
            frame_number = int(metadata["frame_number"])
        except (KeyError, TypeError, ValueError) as exc:
            raise RuntimeError(
                f"相机服务 {self._endpoint} 返回非法帧元数据: {metadata}"
            ) from exc
        metadata["server_sequence"] = server_sequence
        metadata["frame_number"] = frame_number

        self._last_server_sequence = server_sequence
        self._cached_image = image
        self._cached_depth = depth
        self._cached_metadata = dict(metadata)
        self._cached_img_size = img_size
        return image, depth, metadata

    def read(
        self,
        img_size: Optional[Tuple[int, int]] = None,
    ) -> Tuple[np.ndarray, Optional[np.ndarray]]:
        image, depth, _ = self.read_with_metadata(img_size)
        return image, depth

    def close(self) -> None:
        self._socket.close(0)
        self._context.term()


class ZMQServerCamera:
    """Continuously acquire frames and serve cached snapshots over ZMQ."""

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
        self._frame_condition = threading.Condition()
        self._latest_frame: Optional[
            Tuple[np.ndarray, Optional[np.ndarray], Dict[str, Any]]
        ] = None
        self._capture_error: Optional[str] = None
        self._server_sequence = -1
        self._capture_thread: Optional[threading.Thread] = None
        self._last_error_print_monotonic = float("-inf")
        self._closed = False

    def _read_camera_frame(
        self,
    ) -> Tuple[np.ndarray, Optional[np.ndarray], Dict[str, Any]]:
        read_with_metadata = getattr(self._camera, "read_with_metadata", None)
        if callable(read_with_metadata):
            image, depth, metadata = read_with_metadata(None)
            metadata = dict(metadata)
        else:
            image, depth = self._camera.read(None)
            metadata = {}

        # Detach cached data from camera SDK buffers before the next capture.
        image = np.array(image, copy=True, order="C")
        if depth is not None:
            depth = np.array(depth, copy=True, order="C")
        return image, depth, metadata

    def _capture_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                image, depth, metadata = self._read_camera_frame()
            except Exception as exc:  # noqa: BLE001
                if self._stop_event.is_set():
                    break
                error = f"{type(exc).__name__}: {exc}"
                now = time.monotonic()
                if now - self._last_error_print_monotonic >= 1.0:
                    print(f"Camera background capture failed: {error}")
                    self._last_error_print_monotonic = now
                with self._frame_condition:
                    self._capture_error = error
                    self._frame_condition.notify_all()
                self._stop_event.wait(0.05)
                continue

            with self._frame_condition:
                self._server_sequence += 1
                metadata.setdefault("frame_number", self._server_sequence)
                metadata.setdefault("capture_monotonic", time.monotonic())
                metadata.setdefault("metadata_source", "camera")
                metadata["server_sequence"] = self._server_sequence
                self._latest_frame = (image, depth, metadata)
                self._capture_error = None
                self._frame_condition.notify_all()

    def _start_capture_thread(self) -> None:
        if self._capture_thread is not None:
            return
        self._capture_thread = threading.Thread(
            target=self._capture_loop,
            daemon=True,
            name="camera-background-capture",
        )
        self._capture_thread.start()
        print(f"Camera background capture started: {self._camera}")

    def _wait_for_snapshot(
        self,
        after_server_sequence: Optional[int],
        wait_for_new_frame: bool,
    ) -> Tuple[np.ndarray, Optional[np.ndarray], Dict[str, Any]]:
        deadline = time.monotonic() + DEFAULT_CAMERA_TIMEOUT_MS / 1000.0
        with self._frame_condition:
            while True:
                if self._capture_error is not None:
                    raise RuntimeError(self._capture_error)
                if self._latest_frame is not None:
                    sequence = int(self._latest_frame[2]["server_sequence"])
                    if (
                        not wait_for_new_frame
                        or after_server_sequence is None
                        or sequence > after_server_sequence
                    ):
                        image, depth, metadata = self._latest_frame
                        return image, depth, dict(metadata)
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("等待相机后台采集新帧超时")
                self._frame_condition.wait(timeout=remaining)

    @staticmethod
    def _resize_snapshot(
        image: np.ndarray,
        depth: Optional[np.ndarray],
        img_size: Optional[Tuple[int, int]],
    ) -> Tuple[np.ndarray, Optional[np.ndarray]]:
        if img_size is None:
            return image, depth
        import cv2

        resized_image = cv2.resize(image, img_size)
        if depth is None:
            return resized_image, None
        resized_depth = cv2.resize(depth, img_size)
        if depth.ndim == 3 and resized_depth.ndim == 2:
            resized_depth = resized_depth[:, :, None]
        return resized_image, resized_depth

    def _legacy_after_sequence(self) -> Optional[int]:
        with self._frame_condition:
            if self._latest_frame is None:
                return None
            return int(self._latest_frame[2]["server_sequence"])

    def serve(self) -> None:
        """Serve requests while a dedicated thread continuously acquires."""

        self._start_capture_thread()
        self._socket.setsockopt(zmq.RCVTIMEO, DEFAULT_CAMERA_SERVER_POLL_MS)
        while not self._stop_event.is_set():
            try:
                message = self._socket.recv()
            except zmq.Again:
                continue
            except zmq.ZMQError:
                if self._stop_event.is_set():
                    break
                raise

            request = pickle.loads(message)
            is_v2 = (
                isinstance(request, dict)
                and request.get(CAMERA_PROTOCOL_KEY) == CAMERA_PROTOCOL_VERSION
            )
            if is_v2:
                img_size = request.get("img_size")
                include_depth = bool(request.get("include_depth", True))
                wait_for_new_frame = bool(
                    request.get("wait_for_new_frame", True)
                )
                raw_after_sequence = request.get("after_server_sequence")
                after_server_sequence = (
                    None
                    if raw_after_sequence is None
                    else int(raw_after_sequence)
                )
            else:
                # Legacy protocol sent only img_size and expected every request
                # to block until a newly captured RGB+depth frameset arrived.
                img_size = request
                include_depth = True
                wait_for_new_frame = True
                after_server_sequence = self._legacy_after_sequence()

            try:
                image, depth, metadata = self._wait_for_snapshot(
                    after_server_sequence,
                    wait_for_new_frame,
                )
                server_sequence = int(metadata["server_sequence"])
                unchanged = (
                    is_v2
                    and not wait_for_new_frame
                    and after_server_sequence is not None
                    and server_sequence == after_server_sequence
                )
                if unchanged:
                    response: Any = {
                        CAMERA_PROTOCOL_KEY: CAMERA_PROTOCOL_VERSION,
                        CAMERA_UNCHANGED_KEY: True,
                        "metadata": metadata,
                    }
                else:
                    image, depth = self._resize_snapshot(
                        image,
                        depth,
                        img_size,
                    )
                    if is_v2:
                        response = {
                            CAMERA_PROTOCOL_KEY: CAMERA_PROTOCOL_VERSION,
                            CAMERA_UNCHANGED_KEY: False,
                            "image": image,
                            "metadata": metadata,
                        }
                        if include_depth:
                            response["depth"] = depth
                    else:
                        response = (image, depth)
            except Exception as exc:  # noqa: BLE001
                error = f"{type(exc).__name__}: {exc}"
                print(f"Camera snapshot request failed: {error}")
                response = {CAMERA_ERROR_KEY: error}

            self._socket.send(
                pickle.dumps(response, protocol=pickle.HIGHEST_PROTOCOL)
            )

    def stop(self) -> None:
        """Signal both request serving and background capture to stop."""

        self._stop_event.set()
        with self._frame_condition:
            self._frame_condition.notify_all()

    def close(self) -> None:
        if self._closed:
            return
        self.stop()
        capture_thread = self._capture_thread
        if (
            capture_thread is not None
            and capture_thread is not threading.current_thread()
        ):
            capture_thread.join(timeout=1.0)

        close_camera = getattr(self._camera, "close", None)
        if close_camera is not None:
            close_camera()
        if capture_thread is not None and capture_thread.is_alive():
            capture_thread.join(timeout=1.0)

        self._socket.close(0)
        self._context.term()
        self._closed = True
