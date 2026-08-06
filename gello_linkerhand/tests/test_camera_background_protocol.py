import pickle
import socket
import threading
import time
import unittest
from pathlib import Path

import numpy as np
import zmq

from gello.zmq_core.camera_node import (
    ZMQClientCamera,
    ZMQServerCamera,
    _protocol_mismatch_message,
)


def _unused_local_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


class _ControlledMetadataCamera:
    def __init__(self):
        self._condition = threading.Condition()
        self._permits = 1
        self._closed = False
        self.frame_count = 0

    def allow_next(self) -> None:
        with self._condition:
            self._permits += 1
            self._condition.notify_all()

    def read_with_metadata(self, img_size=None):
        del img_size
        with self._condition:
            while self._permits == 0 and not self._closed:
                self._condition.wait()
            if self._closed:
                raise RuntimeError("camera closed")
            self._permits -= 1
            self.frame_count += 1
            frame_number = self.frame_count
        image = np.full((3, 4, 3), frame_number, dtype=np.uint8)
        depth = np.full((3, 4, 1), frame_number, dtype=np.uint16)
        return image, depth, {
            "frame_number": frame_number,
            "hardware_timestamp_ms": frame_number * 33.333,
            "timestamp_domain": "hardware_clock",
            "capture_monotonic": time.monotonic(),
        }

    def close(self) -> None:
        with self._condition:
            self._closed = True
            self._condition.notify_all()


class CameraBackgroundProtocolTest(unittest.TestCase):
    def setUp(self) -> None:
        self.port = _unused_local_port()
        self.camera = _ControlledMetadataCamera()
        self.server = ZMQServerCamera(
            self.camera,
            port=self.port,
            host="127.0.0.1",
        )
        self.server_thread = threading.Thread(
            target=self.server.serve,
            daemon=True,
        )
        self.server_thread.start()
        deadline = time.monotonic() + 2.0
        while self.camera.frame_count < 1 and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertEqual(self.camera.frame_count, 1)

    def tearDown(self) -> None:
        self.server.stop()
        self.camera.allow_next()
        self.server_thread.join(timeout=2.0)
        self.server.close()
        self.assertFalse(self.server_thread.is_alive())

    def test_latest_rgb_only_uses_lightweight_unchanged_response(self) -> None:
        client = ZMQClientCamera(
            port=self.port,
            host="127.0.0.1",
            timeout_ms=2000,
            include_depth=False,
            wait_for_new_frame=False,
        )
        try:
            first_image, first_depth, first_metadata = (
                client.read_with_metadata()
            )
            self.assertIsNone(first_depth)
            self.assertEqual(first_metadata["frame_number"], 1)
            self.assertIn("hardware_timestamp_ms", first_metadata)

            # No capture permit was released. The server returns only an
            # unchanged marker, and the client reuses its local array instead
            # of retransmitting or reallocating the RGB image.
            repeated_image, repeated_depth, repeated_metadata = (
                client.read_with_metadata()
            )
            self.assertIs(repeated_image, first_image)
            self.assertIsNone(repeated_depth)
            self.assertEqual(repeated_metadata, first_metadata)

            # Capture progresses in the background without another request.
            self.camera.allow_next()
            deadline = time.monotonic() + 2.0
            while self.camera.frame_count < 2 and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertEqual(self.camera.frame_count, 2)
            next_image, next_depth, next_metadata = client.read_with_metadata()
            self.assertIsNone(next_depth)
            self.assertIsNot(next_image, first_image)
            self.assertEqual(int(next_image[0, 0, 0]), 2)
            self.assertEqual(next_metadata["frame_number"], 2)
            self.assertGreater(
                next_metadata["server_sequence"],
                first_metadata["server_sequence"],
            )
        finally:
            client.close()

    def test_legacy_request_waits_for_new_rgb_and_depth_pair(self) -> None:
        context = zmq.Context()
        client = context.socket(zmq.REQ)
        client.setsockopt(zmq.LINGER, 0)
        client.setsockopt(zmq.RCVTIMEO, 2000)
        client.connect(f"tcp://127.0.0.1:{self.port}")
        try:
            client.send(pickle.dumps(None))
            release = threading.Timer(0.05, self.camera.allow_next)
            release.start()
            image, depth = pickle.loads(client.recv())
            release.join(timeout=1.0)
            self.assertEqual(int(image[0, 0, 0]), 2)
            self.assertEqual(int(depth[0, 0, 0]), 2)
        finally:
            client.close(0)
            context.term()


class CameraProtocolMismatchMessageTest(unittest.TestCase):
    def test_legacy_resize_error_has_actionable_restart_command(self) -> None:
        message = _protocol_mismatch_message(
            "tcp://127.0.0.1:5000",
            "OpenCV error in resize: Can't parse 'dsize'. "
            "Input argument doesn't provide sequence protocol",
        )

        self.assertIsNotNone(message)
        self.assertIn("相机服务协议不兼容", message)
        project_root = Path(__file__).resolve().parents[1]
        self.assertIn(str(project_root), message)
        self.assertIn("launch_camera_nodes.py", message)

    def test_unrelated_camera_error_is_not_mislabeled(self) -> None:
        self.assertIsNone(
            _protocol_mismatch_message(
                "tcp://127.0.0.1:5000",
                "RuntimeError: Frame didn't arrive within 5000",
            )
        )


if __name__ == "__main__":
    unittest.main()
