import math
import unittest

from gello.hand_io import (
    MATRIX_TOUCH_COLUMNS,
    MATRIX_TOUCH_FINGER_KEYS,
    MATRIX_TOUCH_ROWS,
    MSG_HAND_COMMAND,
    O6_NUM_DOFS,
    TOUCH_DIM,
    TOUCH_SHAPE,
    HandIOProtocolError,
    coerce_matrix_touch,
    coerce_vector,
    make_message,
    normalize_matrix_touch,
    validate_message,
)


def _matrix_payload():
    values = iter(range(TOUCH_DIM))
    return {
        key: [
            [next(values) for _ in range(MATRIX_TOUCH_COLUMNS)]
            for _ in range(MATRIX_TOUCH_ROWS)
        ]
        for key in MATRIX_TOUCH_FINGER_KEYS
    }


class HandIOProtocolTest(unittest.TestCase):
    def test_versioned_message_round_trip(self) -> None:
        message = make_message(
            MSG_HAND_COMMAND,
            7,
            123.5,
            position=[0, 1, 2, 3, 4, 5],
        )
        parsed = validate_message(message, MSG_HAND_COMMAND)
        self.assertEqual(parsed["seq"], 7)
        self.assertEqual(parsed["position"], [0, 1, 2, 3, 4, 5])

    def test_coerce_vector_rejects_wrong_shape_and_non_finite(self) -> None:
        cases = (
            [0, 1],
            [0, 1, 2, 3, 4, math.inf],
            [0, 1, 2, 3, 4, math.nan],
        )
        for values in cases:
            with self.subTest(values=values), self.assertRaises(HandIOProtocolError):
                coerce_vector(values, length=O6_NUM_DOFS, label="test")

    def test_coerce_vector_can_clip_motor_range(self) -> None:
        result = coerce_vector(
            [-2, 1, 2, 3, 4, 300],
            length=O6_NUM_DOFS,
            label="test",
            minimum=0,
            maximum=255,
            clip=True,
        )
        self.assertEqual(result, [0, 1, 2, 3, 4, 255])

    def test_validate_message_rejects_protocol_mismatch(self) -> None:
        with self.assertRaises(HandIOProtocolError):
            validate_message(
                {"version": 999, "type": MSG_HAND_COMMAND}, MSG_HAND_COMMAND
            )

    def test_normalize_matrix_touch_preserves_finger_row_column_order(self) -> None:
        self.assertEqual(normalize_matrix_touch(_matrix_payload()), list(range(TOUCH_DIM)))

    def test_normalize_matrix_touch_rejects_missing_finger(self) -> None:
        payload = _matrix_payload()
        del payload["ring_matrix"]
        with self.assertRaisesRegex(HandIOProtocolError, "ring_matrix"):
            normalize_matrix_touch(payload)

    def test_normalize_matrix_touch_rejects_wrong_shape(self) -> None:
        payload = _matrix_payload()
        payload["thumb_matrix"] = payload["thumb_matrix"][:-1]
        with self.assertRaisesRegex(HandIOProtocolError, "期望 10 行"):
            normalize_matrix_touch(payload)

        payload = _matrix_payload()
        payload["index_matrix"][0] = payload["index_matrix"][0][:-1]
        with self.assertRaisesRegex(HandIOProtocolError, "期望 4 列"):
            normalize_matrix_touch(payload)

    def test_normalize_matrix_touch_rejects_invalid_values(self) -> None:
        for value in (math.nan, math.inf, -1, 256):
            payload = _matrix_payload()
            payload["middle_matrix"][3][2] = value
            with self.subTest(value=value), self.assertRaises(HandIOProtocolError):
                normalize_matrix_touch(payload)

    def test_coerce_matrix_touch_requires_explicit_shape(self) -> None:
        values = list(range(TOUCH_DIM))
        self.assertEqual(coerce_matrix_touch(values, TOUCH_SHAPE), values)
        with self.assertRaisesRegex(HandIOProtocolError, "shape"):
            coerce_matrix_touch(values, (5, 4, 10))
        with self.assertRaisesRegex(HandIOProtocolError, "shape"):
            coerce_matrix_touch(values, (5.9, 10, 4))


if __name__ == "__main__":
    unittest.main()
