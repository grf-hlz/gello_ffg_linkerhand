from threading import Event, Lock
import unittest

import numpy as np

from gello.dynamixel.driver import (
    MAX_CONSECUTIVE_READ_FAILURES,
    DynamixelDriver,
)


class _BrokenSyncRead:
    def txRxPacket(self):
        raise OSError("USB device disconnected")


class _TimeoutSyncRead:
    def txRxPacket(self):
        return -3001


def _driver_for_read_test(sync_read) -> DynamixelDriver:
    driver = DynamixelDriver.__new__(DynamixelDriver)
    driver._ids = [1]
    driver._port = "/dev/test-gello"
    driver._lock = Lock()
    driver._stop_thread = Event()
    driver._read_error = None
    driver._groupSyncRead = sync_read
    driver._joint_angles = np.zeros(1, dtype=int)
    driver._velocities = np.zeros(1, dtype=int)
    driver._is_fake = False
    return driver


class DynamixelDisconnectTest(unittest.TestCase):
    def test_serial_disconnect_reaches_control_thread(self):
        driver = _driver_for_read_test(_BrokenSyncRead())

        driver._read_joint_states()

        self.assertTrue(driver._stop_thread.is_set())
        with self.assertRaisesRegex(RuntimeError, "GELLO Dynamixel 通信中断"):
            driver.get_joints()

    def test_repeated_comm_timeouts_stop_reader(self):
        driver = _driver_for_read_test(_TimeoutSyncRead())

        driver._read_joint_states()

        self.assertTrue(driver._stop_thread.is_set())
        self.assertIn(str(MAX_CONSECUTIVE_READ_FAILURES), str(driver._read_error))
        with self.assertRaisesRegex(RuntimeError, "consecutive reads"):
            driver.get_positions_and_velocities()


if __name__ == "__main__":
    unittest.main()
