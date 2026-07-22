"""ROS 2 hand bridge wire protocol shared by the Conda-side wrappers.

The bridge deliberately uses small JSON messages instead of pickle so the ROS 2
Python process and the Conda process do not need to trust or import each other's
Python objects.  Keep this module free of ROS imports; it is also imported by the
standalone bridge script.
"""

from __future__ import annotations

import math
import operator
from collections.abc import Mapping, Sequence
from typing import Any

PROTOCOL_VERSION = 3

O6_NUM_DOFS = 6
MATRIX_TOUCH_FINGER_KEYS = (
    "thumb_matrix",
    "index_matrix",
    "middle_matrix",
    "ring_matrix",
    "little_matrix",
)
MATRIX_TOUCH_FINGER_NAMES = ("thumb", "index", "middle", "ring", "little")

# The installed O6 driver allocates 10 rows x 4 columns for each finger, and
# historical ROS logs from this exact hand repeatedly confirm ``10×4`` after
# the driver's initial placeholder frame.  Keep the shape fixed in the wire
# protocol and dataset schema so a firmware/layout change fails loudly instead
# of silently corrupting recorded episodes.
MATRIX_TOUCH_ROWS = 10
MATRIX_TOUCH_COLUMNS = 4
TOUCH_SHAPE = (
    len(MATRIX_TOUCH_FINGER_KEYS),
    MATRIX_TOUCH_ROWS,
    MATRIX_TOUCH_COLUMNS,
)
TOUCH_DIM = math.prod(TOUCH_SHAPE)
TOUCH_NAMES = ("finger", "row", "column")
TOUCH_SOURCE_MATRIX = "matrix_touch_raw"

O6_JOINT_NAMES = (
    "thumb_flex",
    "thumb_abad",
    "index_flex",
    "middle_flex",
    "ring_flex",
    "pinky_flex",
)
# The official O6 right-hand gesture file uses 70 for the open thumb ab/ad motor.
# The remaining flexion motors are fully open at 255.
O6_SAFE_OPEN = (255.0, 70.0, 255.0, 255.0, 255.0, 255.0)

DEFAULT_BRIDGE_HOST = "127.0.0.1"
DEFAULT_GLOVE_PORT = 6010
DEFAULT_HAND_TELEMETRY_PORT = 6011
DEFAULT_HAND_COMMAND_PORT = 6012

MSG_GLOVE_COMMAND = "glove_command"
MSG_HAND_COMMAND = "hand_command"
MSG_HAND_TELEMETRY = "hand_telemetry"


class HandIOProtocolError(ValueError):
    """Raised when a bridge message violates the integration contract."""


def tcp_endpoint(host: str, port: int) -> str:
    """Return a validated TCP endpoint used by the local ZMQ bridge."""

    if not host:
        raise ValueError("host 不能为空")
    if not 1 <= int(port) <= 65535:
        raise ValueError(f"端口超出范围: {port}")
    return f"tcp://{host}:{int(port)}"


def coerce_vector(
    values: Sequence[Any],
    *,
    length: int,
    label: str,
    minimum: float | None = None,
    maximum: float | None = None,
    clip: bool = False,
) -> list[float]:
    """Validate and convert a fixed-length numeric sequence.

    NaN and infinity are rejected.  When ``clip`` is false, values outside the
    requested range are rejected instead of silently altering recorded actions.
    """

    if isinstance(values, (str, bytes)) or not isinstance(values, Sequence):
        raise HandIOProtocolError(f"{label} 必须是长度 {length} 的数值序列")
    if len(values) != length:
        raise HandIOProtocolError(f"{label} 期望 {length} 维，收到 {len(values)} 维")

    result: list[float] = []
    for index, value in enumerate(values):
        try:
            number = float(value)
        except (TypeError, ValueError) as exc:
            raise HandIOProtocolError(f"{label}[{index}] 不是数值: {value!r}") from exc
        if not math.isfinite(number):
            raise HandIOProtocolError(f"{label}[{index}] 不是有限数: {number}")
        if minimum is not None and number < minimum:
            if not clip:
                raise HandIOProtocolError(f"{label}[{index}]={number} 小于 {minimum}")
            number = minimum
        if maximum is not None and number > maximum:
            if not clip:
                raise HandIOProtocolError(f"{label}[{index}]={number} 大于 {maximum}")
            number = maximum
        result.append(number)
    return result


def normalize_matrix_touch(payload: Mapping[str, Any]) -> list[float]:
    """Validate and flatten the five O6 ``get_matrix_touch`` matrices.

    The ROS driver publishes a JSON object on
    ``/cb_right_hand_matrix_touch``.  Values are flattened in deterministic
    finger-major, row-major, column-major order for JSON/ZMQ transport.  The
    receiver restores :data:`TOUCH_SHAPE` before exposing the observation.
    """

    if not isinstance(payload, Mapping):
        raise HandIOProtocolError("matrix touch 必须是 JSON object")

    flattened: list[Any] = []
    for finger_key in MATRIX_TOUCH_FINGER_KEYS:
        if finger_key not in payload:
            raise HandIOProtocolError(f"matrix touch 缺少字段 {finger_key}")
        matrix = payload[finger_key]
        if isinstance(matrix, (str, bytes)) or not isinstance(matrix, Sequence):
            raise HandIOProtocolError(
                f"matrix touch {finger_key} 必须是 {MATRIX_TOUCH_ROWS}×"
                f"{MATRIX_TOUCH_COLUMNS} 二维数组"
            )
        if len(matrix) != MATRIX_TOUCH_ROWS:
            raise HandIOProtocolError(
                f"matrix touch {finger_key} 期望 {MATRIX_TOUCH_ROWS} 行，"
                f"收到 {len(matrix)} 行"
            )
        for row_index, row in enumerate(matrix):
            if isinstance(row, (str, bytes)) or not isinstance(row, Sequence):
                raise HandIOProtocolError(
                    f"matrix touch {finger_key}[{row_index}] 必须是数值序列"
                )
            if len(row) != MATRIX_TOUCH_COLUMNS:
                raise HandIOProtocolError(
                    f"matrix touch {finger_key}[{row_index}] 期望 "
                    f"{MATRIX_TOUCH_COLUMNS} 列，收到 {len(row)} 列"
                )
            flattened.extend(row)

    return coerce_vector(
        flattened,
        length=TOUCH_DIM,
        label="matrix touch",
        minimum=0.0,
        maximum=255.0,
    )


def coerce_matrix_touch(
    values: Sequence[Any], shape: Sequence[Any]
) -> list[float]:
    """Validate a flattened matrix-touch payload and its explicit shape."""

    if isinstance(shape, (str, bytes)) or not isinstance(shape, Sequence):
        raise HandIOProtocolError(
            f"matrix touch shape 期望 {TOUCH_SHAPE}，收到 {shape!r}"
        )
    try:
        # ``operator.index`` only accepts actual integers.  Using ``int`` here
        # would silently turn malformed metadata such as 5.9 into 5.
        normalized_shape = tuple(operator.index(value) for value in shape)
    except TypeError as exc:
        raise HandIOProtocolError(
            f"matrix touch shape 期望 {TOUCH_SHAPE}，收到 {shape!r}"
        ) from exc
    if normalized_shape != TOUCH_SHAPE:
        raise HandIOProtocolError(
            f"matrix touch shape 期望 {TOUCH_SHAPE}，收到 {normalized_shape}"
        )
    return coerce_vector(
        values,
        length=TOUCH_DIM,
        label="matrix touch",
        minimum=0.0,
        maximum=255.0,
    )


def make_message(message_type: str, sequence: int, timestamp: float, **payload: Any) -> dict[str, Any]:
    """Build a versioned JSON-serializable bridge message."""

    return {
        "version": PROTOCOL_VERSION,
        "type": message_type,
        "seq": int(sequence),
        "time": float(timestamp),
        **payload,
    }


def validate_message(message: Any, expected_type: str) -> Mapping[str, Any]:
    """Validate the common envelope of a received bridge message."""

    if not isinstance(message, Mapping):
        raise HandIOProtocolError("桥接消息必须是 JSON object")
    version = message.get("version")
    if version != PROTOCOL_VERSION:
        raise HandIOProtocolError(
            f"桥接协议版本不一致: 收到 {version!r}，期望 {PROTOCOL_VERSION}"
        )
    message_type = message.get("type")
    if message_type != expected_type:
        raise HandIOProtocolError(
            f"桥接消息类型不一致: 收到 {message_type!r}，期望 {expected_type!r}"
        )
    return message
