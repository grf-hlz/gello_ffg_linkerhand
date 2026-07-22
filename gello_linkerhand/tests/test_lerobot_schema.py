import tempfile
import unittest
from pathlib import Path

import numpy as np

from lerobot.datasets.lerobot_dataset import LeRobotDataset

from gello.hand_io import TOUCH_NAMES, TOUCH_SHAPE
from gello.utils.control_utils import build_lerobot_features


class LeRobotSchemaTest(unittest.TestCase):
    def test_v3_metadata_has_expected_business_features(self) -> None:
        features = build_lerobot_features(collect_touch=True)
        with tempfile.TemporaryDirectory() as directory:
            dataset = LeRobotDataset.create(
                repo_id="local/schema_test",
                root=Path(directory) / "dataset",
                fps=30,
                features=features,
                robot_type="ur5_linkerhand_o6",
            )
            actual = dataset.meta.features
            self.assertEqual(tuple(actual["observation.state"]["shape"]), (12,))
            self.assertEqual(tuple(actual["action"]["shape"]), (12,))
            self.assertEqual(
                tuple(actual["observation.touch"]["shape"]), TOUCH_SHAPE
            )
            self.assertEqual(
                actual["observation.touch"]["names"], list(TOUCH_NAMES)
            )
            self.assertEqual(
                tuple(actual["observation.images.base"]["shape"]), (480, 640, 3)
            )
            self.assertEqual(
                tuple(actual["observation.images.wrist"]["shape"]), (480, 640, 3)
            )
            self.assertEqual(dataset.fps, 30)

            dataset.add_frame(
                {
                    "observation.state": np.zeros(12, dtype=np.float32),
                    "action": np.zeros(12, dtype=np.float32),
                    "observation.touch": np.arange(
                        np.prod(TOUCH_SHAPE), dtype=np.float32
                    ).reshape(TOUCH_SHAPE),
                    "observation.images.base": np.zeros(
                        (480, 640, 3), dtype=np.uint8
                    ),
                    "observation.images.wrist": np.zeros(
                        (480, 640, 3), dtype=np.uint8
                    ),
                    "task": "matrix schema smoke test",
                }
            )
            self.assertEqual(dataset.episode_buffer["size"], 1)


if __name__ == "__main__":
    unittest.main()
