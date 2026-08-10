"""Unified Pygame dashboard for teleoperation and data collection.

The dashboard deliberately consumes only the observation dictionary already
available to the control loop.  It does not open cameras, import ROS, publish
robot commands, or own any recording state.  This keeps visualization a
read-only view of the exact wrist/base/touch samples used by the recorder.
"""

from __future__ import annotations

import multiprocessing as mp
import os
from queue import Empty, Full
import time
import traceback
import warnings
from typing import Any, Mapping, Optional, Sequence

import numpy as np

# pygame 2.6.1 still imports pkg_resources internally. Suppress only that
# third-party deprecation warning so actual teleoperation errors remain clear.
with warnings.catch_warnings():
    warnings.filterwarnings(
        "ignore",
        message=r"pkg_resources is deprecated as an API.*",
        category=UserWarning,
    )
    import pygame


DEFAULT_WINDOW_SIZE = (1600, 960)
DEFAULT_RENDER_FPS = 30.0
DASHBOARD_CAMERA_SHAPE = (480, 640, 3)
DASHBOARD_TOUCH_SHAPE = (5, 10, 4)
DASHBOARD_OBSERVATION_SCALARS = (
    "wrist_frame_number",
    "base_frame_number",
    "wrist_capture_monotonic",
    "base_capture_monotonic",
    "hand_touch_ready",
    "hand_touch_source",
    "hand_touch_age",
)

BACKGROUND = (9, 13, 22)
PANEL = (18, 24, 36)
PANEL_ALT = (23, 30, 44)
PANEL_BORDER = (48, 60, 80)
TEXT = (235, 241, 250)
TEXT_MUTED = (143, 157, 179)
CYAN = (42, 207, 224)
BLUE = (75, 137, 255)
GREEN = (55, 207, 139)
AMBER = (245, 178, 66)
RED = (247, 91, 91)
PURPLE = (170, 116, 255)

FINGER_NAMES = ("THUMB", "INDEX", "MIDDLE", "RING", "LITTLE")


def tactile_heat_color(value: float) -> tuple[int, int, int]:
    """Map a raw 0..255 taxel value to a perceptually ordered heat color."""

    normalized = float(np.clip(value, 0.0, 255.0)) / 255.0
    stops = (
        (0.00, (17, 28, 53)),
        (0.18, (31, 75, 122)),
        (0.42, (25, 177, 190)),
        (0.68, (244, 205, 73)),
        (0.86, (244, 126, 54)),
        (1.00, (238, 62, 80)),
    )
    for index in range(1, len(stops)):
        right_position, right_color = stops[index]
        left_position, left_color = stops[index - 1]
        if normalized <= right_position:
            span = right_position - left_position
            alpha = (normalized - left_position) / span
            return tuple(
                int(round(left + (right - left) * alpha))
                for left, right in zip(left_color, right_color)
            )
    return stops[-1][1]


def _scalar(observation: Mapping[str, Any], key: str) -> Optional[float]:
    """Read one finite scalar from an observation without raising in the GUI."""

    if key not in observation:
        return None
    try:
        values = np.asarray(observation[key]).reshape(-1)
        if values.size != 1 or not np.isfinite(values[0]):
            return None
        return float(values[0])
    except (TypeError, ValueError):
        return None


def _shorten(text: str, limit: int) -> str:
    value = str(text)
    if len(value) <= limit:
        return value
    return value[: max(1, limit - 1)] + "…"


class TeleopDashboard:
    """Render cameras, matrix touch, recorder state, and keyboard hints."""

    def __init__(
        self,
        window_size: Sequence[int] = DEFAULT_WINDOW_SIZE,
        render_fps: float = DEFAULT_RENDER_FPS,
        title: str = "GELLO · Linker Hand Teleoperation",
    ) -> None:
        if (
            len(window_size) != 2
            or min(int(value) for value in window_size) <= 0
        ):
            raise ValueError("dashboard window_size 必须包含两个正整数")
        if render_fps <= 0:
            raise ValueError("dashboard render_fps 必须大于 0")

        # Only initialize the subsystems used by this window.  pygame.init()
        # would also start an unnecessary audio stack and extra helper threads.
        pygame.display.init()
        pygame.font.init()
        self._pygame = pygame
        self._screen = pygame.display.set_mode(
            (int(window_size[0]), int(window_size[1])),
            pygame.RESIZABLE | pygame.DOUBLEBUF,
        )
        pygame.display.set_caption(title)
        self._title = title
        self._render_period = 1.0 / float(render_fps)
        self._next_render_monotonic = 0.0
        self._fonts: dict[tuple[int, bool], pygame.font.Font] = {}
        self._font_path = self._find_font_path()
        self._closed = False
        self._cached_observation: Mapping[str, Any] = {}
        self._cached_status: dict[str, Any] = {}
        self._notice: Optional[tuple[str, tuple[int, int, int]]] = None

    @property
    def screen(self) -> pygame.Surface:
        return self._screen

    @staticmethod
    def _find_font_path() -> Optional[str]:
        # Prefer a CJK-capable font because task names may contain Chinese.
        for family in (
            "Noto Sans CJK SC",
            "Noto Sans SC",
            "WenQuanYi Micro Hei",
            "Microsoft YaHei",
            "SimHei",
            "DejaVu Sans",
        ):
            path = pygame.font.match_font(family)
            if path:
                return path
        return None

    def _font(self, size: int, bold: bool = False) -> pygame.font.Font:
        key = (max(8, int(size)), bool(bold))
        font = self._fonts.get(key)
        if font is None:
            font = pygame.font.Font(self._font_path, key[0])
            font.set_bold(key[1])
            self._fonts[key] = font
        return font

    def resize(self, size: Sequence[int]) -> None:
        if self._closed or len(size) != 2:
            return
        width = max(800, int(size[0]))
        height = max(560, int(size[1]))
        self._screen = pygame.display.set_mode(
            (width, height),
            pygame.RESIZABLE | pygame.DOUBLEBUF,
        )
        self._next_render_monotonic = 0.0

    def show_notice(
        self,
        message: str,
        color: tuple[int, int, int] = AMBER,
    ) -> None:
        """Immediately overlay a blocking operation such as video encoding."""

        if self._closed:
            return
        self._notice = (str(message), color)
        self.render(
            self._cached_observation,
            self._cached_status,
            force=True,
        )

    def clear_notice(self) -> None:
        self._notice = None

    def render(
        self,
        observation: Optional[Mapping[str, Any]],
        status: Optional[Mapping[str, Any]] = None,
        *,
        force: bool = False,
    ) -> None:
        if self._closed:
            return
        now = time.monotonic()
        if not force and now < self._next_render_monotonic:
            return
        self._next_render_monotonic = now + self._render_period
        self._cached_observation = observation or {}
        self._cached_status = dict(status or {})

        width, height = self._screen.get_size()
        self._screen.fill(BACKGROUND)
        margin = max(10, min(18, width // 70))
        gap = max(8, min(14, width // 100))
        header_height = max(78, min(92, height // 9))
        footer_height = max(54, min(66, height // 13))

        header = pygame.Rect(
            margin,
            margin,
            width - 2 * margin,
            header_height,
        )
        footer = pygame.Rect(
            margin,
            height - margin - footer_height,
            width - 2 * margin,
            footer_height,
        )
        content_top = header.bottom + gap
        content_bottom = footer.top - gap
        content_height = max(1, content_bottom - content_top)
        touch_height = max(190, min(270, int(content_height * 0.35)))
        camera_height = max(150, content_height - touch_height - gap)
        camera_width = (width - 2 * margin - gap) // 2

        wrist_rect = pygame.Rect(
            margin,
            content_top,
            camera_width,
            camera_height,
        )
        base_rect = pygame.Rect(
            wrist_rect.right + gap,
            content_top,
            width - margin - (wrist_rect.right + gap),
            camera_height,
        )
        tactile_rect = pygame.Rect(
            margin,
            wrist_rect.bottom + gap,
            width - 2 * margin,
            max(1, content_bottom - wrist_rect.bottom - gap),
        )

        self._draw_header(header, self._cached_status, now)
        self._draw_camera_panel(
            wrist_rect,
            "WRIST",
            "wrist",
            self._cached_observation,
            now,
        )
        self._draw_camera_panel(
            base_rect,
            "BASE",
            "base",
            self._cached_observation,
            now,
        )
        self._draw_tactile_panel(tactile_rect, self._cached_observation)
        self._draw_footer(footer, self._cached_status, now)
        if self._notice is not None:
            self._draw_notice(self._notice[0], self._notice[1])
        pygame.display.flip()

    def _draw_panel(self, rect: pygame.Rect) -> None:
        pygame.draw.rect(self._screen, PANEL, rect, border_radius=12)
        pygame.draw.rect(
            self._screen,
            PANEL_BORDER,
            rect,
            width=1,
            border_radius=12,
        )

    def _draw_text(
        self,
        text: str,
        position: tuple[int, int],
        *,
        size: int = 16,
        color: tuple[int, int, int] = TEXT,
        bold: bool = False,
        anchor: str = "topleft",
        max_width: Optional[int] = None,
    ) -> pygame.Rect:
        font = self._font(size, bold)
        value = str(text)
        if max_width is not None and font.size(value)[0] > max_width:
            suffix = "…"
            while value and font.size(value + suffix)[0] > max_width:
                value = value[:-1]
            value += suffix
        surface = font.render(value, True, color)
        rect = surface.get_rect()
        setattr(rect, anchor, position)
        self._screen.blit(surface, rect)
        return rect

    def _draw_header(
        self,
        rect: pygame.Rect,
        status: Mapping[str, Any],
        now: float,
    ) -> None:
        self._draw_panel(rect)
        left = rect.left + 18
        compact = rect.width < 1250
        status_reserved_width = 530 if compact else 620
        self._draw_text(
            "GELLO / LINKER HAND",
            (left, rect.top + 12),
            size=24,
            bold=True,
        )
        task_name = _shorten(str(status.get("task_name", "Teleoperation")), 58)
        self._draw_text(
            f"UNIFIED TELEOP DASHBOARD  ·  {task_name}",
            (left, rect.top + 48),
            size=13,
            color=TEXT_MUTED,
            max_width=max(100, rect.width - status_reserved_width),
        )

        recorder_mode = str(status.get("recorder_mode", "disabled"))
        recorder_labels = {
            "disabled": ("RECORDER", "CONTROL ONLY", TEXT_MUTED),
            "idle": ("RECORDER", "READY", GREEN),
            "recording": ("RECORDER", "● RECORDING", RED),
            "review": ("RECORDER", "REVIEW K / D", AMBER),
            "saving": ("RECORDER", "SAVING", BLUE),
            "closed": ("RECORDER", "CLOSED", TEXT_MUTED),
        }
        recorder = recorder_labels.get(
            recorder_mode,
            ("RECORDER", recorder_mode.upper(), TEXT_MUTED),
        )
        recorded_frames = status.get("recorded_frames")
        if (
            recorder_mode in {"recording", "review"}
            and recorded_frames is not None
        ):
            recorder = (
                recorder[0],
                f"{recorder[1]} · {int(recorded_frames)}F",
                recorder[2],
            )

        arm_mode = str(status.get("arm_mode", "unavailable"))
        arm_labels = {
            "following": ("GELLO / UR5", "FOLLOWING", GREEN),
            "paused": ("GELLO / UR5", "PAUSED", AMBER),
            "resetting_to_pause": ("GELLO / UR5", "HOMING → PAUSE", CYAN),
            "resetting_to_follow": ("GELLO / UR5", "HOMING → FOLLOW", CYAN),
            "syncing_to_leader": ("GELLO / UR5", "SYNCING", BLUE),
            "unavailable": ("GELLO / UR5", "NO SAFETY FSM", TEXT_MUTED),
        }
        arm = arm_labels.get(
            arm_mode,
            ("GELLO / UR5", arm_mode.upper(), TEXT_MUTED),
        )

        episode = status.get("episode_index")
        completed = status.get("completed_episodes")
        episode_value = "--" if episode is None else f"#{int(episode):04d}"
        if completed is not None:
            episode_value += (
                f" · {int(completed)}K"
                if compact
                else f"  ({int(completed)} kept)"
            )

        pill_widths = (142, 158, 172) if compact else (178, 184, 196)
        pill_specs = tuple(
            (*spec, width)
            for spec, width in zip(
                (
                    ("EPISODE", episode_value, PURPLE),
                    (recorder[0], recorder[1], recorder[2]),
                    (arm[0], arm[1], arm[2]),
                ),
                pill_widths,
            )
        )
        x = rect.right - 12
        for label, value, color, pill_width in reversed(pill_specs):
            x -= pill_width
            pill = pygame.Rect(x, rect.top + 10, pill_width - 8, rect.height - 20)
            pygame.draw.rect(self._screen, PANEL_ALT, pill, border_radius=9)
            pygame.draw.rect(
                self._screen,
                color,
                pill,
                width=1,
                border_radius=9,
            )
            pygame.draw.circle(
                self._screen,
                color,
                (pill.left + 13, pill.top + 14),
                4,
            )
            self._draw_text(
                label,
                (pill.left + 23, pill.top + 7),
                size=10,
                color=TEXT_MUTED,
                bold=True,
            )
            self._draw_text(
                value,
                (pill.left + 12, pill.top + 29),
                size=14,
                color=color,
                bold=True,
                max_width=pill.width - 24,
            )
            x -= 5

        runtime = status.get("runtime_seconds")
        if runtime is not None and rect.width >= 1350:
            runtime_value = max(0, int(float(runtime)))
            runtime_text = (
                f"RUN {runtime_value // 3600:02d}:"
                f"{runtime_value % 3600 // 60:02d}:"
                f"{runtime_value % 60:02d}"
            )
            self._draw_text(
                runtime_text,
                (x - 8, rect.centery),
                size=12,
                color=TEXT_MUTED,
                anchor="midright",
            )

    def _draw_camera_panel(
        self,
        rect: pygame.Rect,
        title: str,
        key_prefix: str,
        observation: Mapping[str, Any],
        now: float,
    ) -> None:
        self._draw_panel(rect)
        image_key = f"{key_prefix}_rgb"
        image = observation.get(image_key)
        inner = rect.inflate(-4, -4)
        valid_image = False
        if image is not None:
            try:
                frame = np.asarray(image)
                valid_image = (
                    frame.ndim == 3
                    and frame.shape[0] > 0
                    and frame.shape[1] > 0
                    and frame.shape[2] >= 3
                )
            except (TypeError, ValueError):
                frame = np.empty((0, 0, 3), dtype=np.uint8)
        else:
            frame = np.empty((0, 0, 3), dtype=np.uint8)

        if valid_image:
            frame = frame[:, :, :3]
            if frame.dtype != np.uint8:
                if np.issubdtype(frame.dtype, np.floating) and frame.size:
                    scale = 255.0 if float(np.nanmax(frame)) <= 1.0 else 1.0
                    frame = frame * scale
                frame = np.nan_to_num(frame, nan=0.0, posinf=255.0, neginf=0.0)
                frame = np.clip(frame, 0, 255).astype(np.uint8)
            frame = np.ascontiguousarray(frame)
            source_height, source_width = frame.shape[:2]
            scale = min(inner.width / source_width, inner.height / source_height)
            target_size = (
                max(1, int(source_width * scale)),
                max(1, int(source_height * scale)),
            )
            surface = pygame.image.frombuffer(
                frame.tobytes(),
                (source_width, source_height),
                "RGB",
            )
            if surface.get_size() != target_size:
                surface = pygame.transform.smoothscale(surface, target_size)
            image_rect = surface.get_rect(center=inner.center)
            self._screen.blit(surface, image_rect)
        else:
            pygame.draw.line(
                self._screen,
                PANEL_BORDER,
                inner.topleft,
                inner.bottomright,
                width=1,
            )
            pygame.draw.line(
                self._screen,
                PANEL_BORDER,
                inner.topright,
                inner.bottomleft,
                width=1,
            )
            self._draw_text(
                f"Waiting for {title.lower()} camera…",
                inner.center,
                size=17,
                color=TEXT_MUTED,
                anchor="center",
            )

        self._draw_overlay_label(rect, title, CYAN if valid_image else TEXT_MUTED)
        capture = _scalar(observation, f"{key_prefix}_capture_monotonic")
        age = None if capture is None else max(0.0, now - capture)
        frame_number = _scalar(observation, f"{key_prefix}_frame_number")
        fresh = valid_image and (age is None or age <= 0.5)
        status_color = GREEN if fresh else (AMBER if valid_image else RED)
        metadata = "FRAME --" if frame_number is None else f"FRAME {int(frame_number)}"
        if age is not None:
            metadata += f"  ·  {age * 1000.0:.0f} ms"
        metadata_surface = self._font(11, True).render(metadata, True, TEXT)
        metadata_rect = metadata_surface.get_rect(
            bottomright=(rect.right - 12, rect.bottom - 10)
        )
        background = metadata_rect.inflate(18, 10)
        pygame.draw.rect(self._screen, (8, 12, 20), background, border_radius=7)
        pygame.draw.circle(
            self._screen,
            status_color,
            (background.left + 9, background.centery),
            3,
        )
        metadata_rect.left = background.left + 17
        self._screen.blit(metadata_surface, metadata_rect)

    def _draw_overlay_label(
        self,
        panel_rect: pygame.Rect,
        text: str,
        color: tuple[int, int, int],
    ) -> None:
        font = self._font(13, True)
        text_surface = font.render(text, True, TEXT)
        label = pygame.Rect(
            panel_rect.left + 10,
            panel_rect.top + 10,
            text_surface.get_width() + 30,
            30,
        )
        pygame.draw.rect(self._screen, (8, 12, 20), label, border_radius=7)
        pygame.draw.rect(self._screen, color, label, width=1, border_radius=7)
        pygame.draw.circle(
            self._screen,
            color,
            (label.left + 11, label.centery),
            4,
        )
        self._screen.blit(
            text_surface,
            (label.left + 20, label.centery - text_surface.get_height() // 2),
        )

    def _draw_tactile_panel(
        self,
        rect: pygame.Rect,
        observation: Mapping[str, Any],
    ) -> None:
        self._draw_panel(rect)
        self._draw_overlay_label(rect, "TACTILE MATRIX", PURPLE)
        touch_ready_value = _scalar(observation, "hand_touch_ready")
        touch_source = _scalar(observation, "hand_touch_source")
        source_is_matrix = touch_source is None or touch_source > 0.5
        touch_ready = (
            touch_ready_value is not None
            and touch_ready_value > 0.5
            and source_is_matrix
        )
        touch_age = _scalar(observation, "hand_touch_age")
        touch: Optional[np.ndarray]
        try:
            candidate = np.asarray(observation.get("hand_touch"), dtype=np.float64)
            touch = candidate if candidate.shape == (5, 10, 4) else None
        except (TypeError, ValueError):
            touch = None

        live_color = GREEN if touch_ready and touch is not None else RED
        live_text = "LIVE" if touch_ready and touch is not None else "NO SIGNAL"
        if touch_age is not None:
            live_text += f"  ·  {touch_age * 1000.0:.0f} ms"
        if touch is not None:
            live_text += f"  ·  PEAK {float(np.max(touch)):.0f} / 255"
        self._draw_text(
            live_text,
            (rect.right - 14, rect.top + 24),
            size=12,
            color=live_color,
            bold=True,
            anchor="midright",
        )

        cards_top = rect.top + 48
        cards_bottom = rect.bottom - 10
        cards_height = max(1, cards_bottom - cards_top)
        gap = max(6, min(12, rect.width // 130))
        cards_left = rect.left + 10
        available_width = rect.width - 20 - gap * 4
        card_width = max(1, available_width // 5)

        for finger_index, finger_name in enumerate(FINGER_NAMES):
            left = cards_left + finger_index * (card_width + gap)
            width = (
                rect.right - 10 - left
                if finger_index == len(FINGER_NAMES) - 1
                else card_width
            )
            card = pygame.Rect(left, cards_top, width, cards_height)
            pygame.draw.rect(self._screen, PANEL_ALT, card, border_radius=9)
            pygame.draw.rect(
                self._screen,
                PANEL_BORDER,
                card,
                width=1,
                border_radius=9,
            )
            matrix = (
                np.zeros((10, 4), dtype=np.float64)
                if touch is None
                else np.nan_to_num(
                    touch[finger_index],
                    nan=0.0,
                    posinf=255.0,
                    neginf=0.0,
                )
            )
            peak = float(np.max(matrix))
            total = float(np.sum(matrix))
            self._draw_text(
                finger_name,
                (card.left + 10, card.top + 8),
                size=12,
                bold=True,
            )
            self._draw_text(
                f"MAX {peak:.0f}  ·  Σ {total:.0f}",
                (card.right - 9, card.top + 9),
                size=10,
                color=TEXT_MUTED,
                anchor="topright",
            )

            pressure_fraction = float(
                np.clip(np.mean(matrix) / 255.0, 0.0, 1.0)
            )
            bar = pygame.Rect(card.left + 10, card.top + 30, card.width - 20, 4)
            pygame.draw.rect(self._screen, (38, 48, 65), bar, border_radius=2)
            if pressure_fraction > 0:
                filled = bar.copy()
                filled.width = max(1, int(bar.width * pressure_fraction))
                pygame.draw.rect(
                    self._screen,
                    tactile_heat_color(pressure_fraction * 255.0),
                    filled,
                    border_radius=2,
                )

            matrix_area = pygame.Rect(
                card.left + 8,
                card.top + 40,
                card.width - 16,
                max(1, card.height - 47),
            )
            cell_gap = 2 if matrix_area.height >= 130 else 1
            cell_width = max(
                2,
                min(34, (matrix_area.width - cell_gap * 3) // 4),
            )
            cell_height = max(
                2,
                min(18, (matrix_area.height - cell_gap * 9) // 10),
            )
            grid_width = cell_width * 4 + cell_gap * 3
            grid_height = cell_height * 10 + cell_gap * 9
            grid_left = matrix_area.centerx - grid_width // 2
            grid_top = matrix_area.centery - grid_height // 2
            for row in range(10):
                for column in range(4):
                    value = float(matrix[row, column])
                    cell = pygame.Rect(
                        grid_left + column * (cell_width + cell_gap),
                        grid_top + row * (cell_height + cell_gap),
                        cell_width,
                        cell_height,
                    )
                    pygame.draw.rect(
                        self._screen,
                        tactile_heat_color(value),
                        cell,
                        border_radius=(
                            2 if min(cell_width, cell_height) >= 5 else 0
                        ),
                    )

        if touch is None:
            self._draw_text(
                "Waiting for (5, 10, 4) matrix touch…",
                rect.center,
                size=16,
                color=TEXT_MUTED,
                anchor="center",
            )

    def _draw_footer(
        self,
        rect: pygame.Rect,
        status: Mapping[str, Any],
        now: float,
    ) -> None:
        self._draw_panel(rect)
        recorder_mode = str(status.get("recorder_mode", "disabled"))
        active_keys = {
            "idle": {"S"},
            "recording": {"Q"},
            "review": {"K", "D"},
        }.get(recorder_mode, set())
        key_specs = (
            ("S", "RECORD", GREEN, 106),
            ("Q", "STOP", RED, 98),
            ("K", "KEEP", GREEN, 98),
            ("D", "DELETE", RED, 112),
            ("SPACE", "HOME + PAUSE", AMBER, 178),
            ("ESC", "SAVE + EXIT", TEXT_MUTED, 142),
        )
        x = rect.left + 12
        for key, label, color, width in key_specs:
            if x + width > rect.right - 8:
                break
            chip = pygame.Rect(x, rect.top + 10, width, rect.height - 20)
            is_active = key in active_keys or key in {"SPACE", "ESC"}
            fill = PANEL_ALT if is_active else (16, 21, 31)
            border = color if is_active else PANEL_BORDER
            pygame.draw.rect(self._screen, fill, chip, border_radius=7)
            pygame.draw.rect(
                self._screen,
                border,
                chip,
                width=1,
                border_radius=7,
            )
            key_surface = self._font(11, True).render(
                key,
                True,
                color if is_active else TEXT_MUTED,
            )
            label_surface = self._font(10).render(
                label,
                True,
                TEXT if is_active else TEXT_MUTED,
            )
            self._screen.blit(
                key_surface,
                (chip.left + 9, chip.centery - key_surface.get_height() // 2),
            )
            self._screen.blit(
                label_surface,
                (
                    chip.right - label_surface.get_width() - 9,
                    chip.centery - label_surface.get_height() // 2,
                ),
            )
            x = chip.right + 7

        last_key = status.get("last_key")
        last_key_monotonic = status.get("last_key_monotonic")
        if last_key and last_key_monotonic is not None and rect.width >= 1300:
            age = max(0.0, now - float(last_key_monotonic))
            last_text = f"LAST INPUT  {last_key}  ·  {age:.1f}s ago"
            self._draw_text(
                last_text,
                (rect.right - 14, rect.centery),
                size=11,
                color=CYAN if age < 1.0 else TEXT_MUTED,
                bold=True,
                anchor="midright",
            )

    def _draw_notice(
        self,
        message: str,
        color: tuple[int, int, int],
    ) -> None:
        width, height = self._screen.get_size()
        overlay = pygame.Surface((width, height), pygame.SRCALPHA)
        overlay.fill((3, 6, 12, 165))
        self._screen.blit(overlay, (0, 0))
        box = pygame.Rect(0, 0, min(620, width - 60), 116)
        box.center = (width // 2, height // 2)
        pygame.draw.rect(self._screen, PANEL_ALT, box, border_radius=14)
        pygame.draw.rect(self._screen, color, box, width=2, border_radius=14)
        pygame.draw.circle(
            self._screen,
            color,
            (box.left + 34, box.centery),
            9,
            width=3,
        )
        self._draw_text(
            _shorten(message, 64),
            (box.left + 60, box.centery),
            size=18,
            color=TEXT,
            bold=True,
            anchor="midleft",
            max_width=box.width - 80,
        )

    def close(self) -> None:
        if self._closed:
            return
        pygame.display.quit()
        self._closed = True


def _shared_array_view(
    buffer: Any,
    dtype: np.dtype[Any],
    shape: tuple[int, ...],
) -> np.ndarray:
    """Create a NumPy view over a multiprocessing RawArray."""

    return np.frombuffer(buffer, dtype=dtype).reshape(shape)


def _drain_latest(message_queue: Any, current: Any) -> Any:
    """Drain a multiprocessing queue and keep only its newest item."""

    while True:
        try:
            current = message_queue.get_nowait()
        except Empty:
            return current


def _put_latest(message_queue: Any, item: Any) -> bool:
    """Replace a bounded queue item without ever blocking the control loop."""

    try:
        message_queue.put_nowait(item)
        return True
    except Full:
        try:
            message_queue.get_nowait()
        except Empty:
            # multiprocessing.Queue may have reserved its capacity before its
            # feeder thread makes the old item readable.  Dropping this visual
            # update is safer than waiting in the robot control loop.
            return False
        try:
            message_queue.put_nowait(item)
            return True
        except Full:
            return False


def _dashboard_process_main(
    window_size: tuple[int, int],
    render_fps: float,
    title: str,
    wrist_buffer: Any,
    base_buffer: Any,
    touch_buffer: Any,
    scalar_buffer: Any,
    validity_buffer: Any,
    snapshot_lock: Any,
    snapshot_sequence: Any,
    presented_sequence: Any,
    status_queue: Any,
    command_queue: Any,
    key_queue: Any,
    stop_event: Any,
    ready_event: Any,
    error_connection: Any,
) -> None:
    """Own all SDL/Pygame calls in an isolated visualization process."""

    dashboard: Optional[TeleopDashboard] = None
    try:
        try:
            os.nice(5)
        except OSError:
            # Visualization isolation remains correct even when the platform
            # does not permit changing process niceness.
            pass
        dashboard = TeleopDashboard(
            window_size=window_size,
            render_fps=render_fps,
            title=title,
        )
        shared_wrist = _shared_array_view(
            wrist_buffer,
            np.dtype(np.uint8),
            DASHBOARD_CAMERA_SHAPE,
        )
        shared_base = _shared_array_view(
            base_buffer,
            np.dtype(np.uint8),
            DASHBOARD_CAMERA_SHAPE,
        )
        shared_touch = _shared_array_view(
            touch_buffer,
            np.dtype(np.float32),
            DASHBOARD_TOUCH_SHAPE,
        )
        shared_scalars = _shared_array_view(
            scalar_buffer,
            np.dtype(np.float64),
            (len(DASHBOARD_OBSERVATION_SCALARS),),
        )
        shared_validity = _shared_array_view(
            validity_buffer,
            np.dtype(np.uint8),
            (3 + len(DASHBOARD_OBSERVATION_SCALARS),),
        )

        local_wrist = np.zeros(DASHBOARD_CAMERA_SHAPE, dtype=np.uint8)
        local_base = np.zeros(DASHBOARD_CAMERA_SHAPE, dtype=np.uint8)
        local_touch = np.zeros(DASHBOARD_TOUCH_SHAPE, dtype=np.float32)
        local_scalars = np.zeros(
            len(DASHBOARD_OBSERVATION_SCALARS),
            dtype=np.float64,
        )
        local_validity = np.zeros(
            3 + len(DASHBOARD_OBSERVATION_SCALARS),
            dtype=np.uint8,
        )
        local_sequence = 0
        latest_status: Mapping[str, Any] = {}
        render_period = 1.0 / float(render_fps)
        next_render = time.monotonic()
        ready_event.set()

        while not stop_event.is_set():
            for event in pygame.event.get():
                if event.type == pygame.KEYDOWN:
                    try:
                        key_queue.put_nowait(int(event.key))
                    except Full:
                        pass
                elif event.type == pygame.QUIT:
                    try:
                        key_queue.put_nowait(int(pygame.K_ESCAPE))
                    except Full:
                        pass
                elif event.type == pygame.VIDEORESIZE:
                    dashboard.resize(event.size)

            latest_status = _drain_latest(status_queue, latest_status)
            while True:
                try:
                    command = command_queue.get_nowait()
                except Empty:
                    break
                if command[0] == "show_notice":
                    dashboard.show_notice(command[1], tuple(command[2]))
                elif command[0] == "clear_notice":
                    dashboard.clear_notice()

            now = time.monotonic()
            if now >= next_render:
                # The renderer may wait for a sub-millisecond producer copy;
                # the producer itself always uses a non-blocking lock attempt.
                with snapshot_lock:
                    sequence = int(snapshot_sequence.value)
                    if sequence != local_sequence:
                        np.copyto(local_wrist, shared_wrist)
                        np.copyto(local_base, shared_base)
                        np.copyto(local_touch, shared_touch)
                        np.copyto(local_scalars, shared_scalars)
                        np.copyto(local_validity, shared_validity)
                        local_sequence = sequence

                observation: dict[str, Any] = {}
                if local_validity[0]:
                    observation["wrist_rgb"] = local_wrist
                if local_validity[1]:
                    observation["base_rgb"] = local_base
                if local_validity[2]:
                    observation["hand_touch"] = local_touch
                for index, key in enumerate(DASHBOARD_OBSERVATION_SCALARS):
                    if not local_validity[3 + index]:
                        continue
                    value = float(local_scalars[index])
                    observation[key] = (
                        int(value) if key.endswith("frame_number") else value
                    )
                dashboard.render(
                    observation,
                    latest_status,
                    force=True,
                )
                presented_sequence.value = local_sequence
                while next_render <= now:
                    next_render += render_period

            wait_seconds = max(0.001, min(0.004, next_render - time.monotonic()))
            stop_event.wait(wait_seconds)
    except BaseException:
        try:
            error_connection.send(traceback.format_exc())
        except (BrokenPipeError, EOFError, OSError):
            pass
        ready_event.set()
    finally:
        if dashboard is not None:
            dashboard.close()
        try:
            error_connection.close()
        except OSError:
            pass


class TeleopDashboardProcess:
    """Non-blocking proxy for the isolated Pygame visualization process.

    Camera and tactile samples use fixed-size shared memory.  The control loop
    attempts the snapshot lock without waiting; if the renderer is copying at
    that exact moment, only that visual update is dropped.  Recorder samples,
    robot commands, and keyboard polling never wait for drawing or display I/O.
    """

    def __init__(
        self,
        window_size: Sequence[int] = DEFAULT_WINDOW_SIZE,
        render_fps: float = DEFAULT_RENDER_FPS,
        title: str = "GELLO · Linker Hand Teleoperation",
        startup_timeout: float = 10.0,
    ) -> None:
        if (
            len(window_size) != 2
            or min(int(value) for value in window_size) <= 0
        ):
            raise ValueError("dashboard window_size 必须包含两个正整数")
        if render_fps <= 0:
            raise ValueError("dashboard render_fps 必须大于 0")
        if startup_timeout <= 0:
            raise ValueError("dashboard startup_timeout 必须大于 0")

        self._render_period = 1.0 / float(render_fps)
        self._next_publish_monotonic = time.monotonic()
        self._closed = False
        self._dropped_visual_updates = 0
        self._last_publish_duration_ms = 0.0
        self._max_publish_duration_ms = 0.0

        self._context = mp.get_context("spawn")
        camera_items = int(np.prod(DASHBOARD_CAMERA_SHAPE))
        touch_items = int(np.prod(DASHBOARD_TOUCH_SHAPE))
        self._wrist_buffer = self._context.RawArray("B", camera_items)
        self._base_buffer = self._context.RawArray("B", camera_items)
        self._touch_buffer = self._context.RawArray("f", touch_items)
        self._scalar_buffer = self._context.RawArray(
            "d",
            len(DASHBOARD_OBSERVATION_SCALARS),
        )
        self._validity_buffer = self._context.RawArray(
            "B",
            3 + len(DASHBOARD_OBSERVATION_SCALARS),
        )
        self._shared_wrist = _shared_array_view(
            self._wrist_buffer,
            np.dtype(np.uint8),
            DASHBOARD_CAMERA_SHAPE,
        )
        self._shared_base = _shared_array_view(
            self._base_buffer,
            np.dtype(np.uint8),
            DASHBOARD_CAMERA_SHAPE,
        )
        self._shared_touch = _shared_array_view(
            self._touch_buffer,
            np.dtype(np.float32),
            DASHBOARD_TOUCH_SHAPE,
        )
        self._shared_scalars = _shared_array_view(
            self._scalar_buffer,
            np.dtype(np.float64),
            (len(DASHBOARD_OBSERVATION_SCALARS),),
        )
        self._shared_validity = _shared_array_view(
            self._validity_buffer,
            np.dtype(np.uint8),
            (3 + len(DASHBOARD_OBSERVATION_SCALARS),),
        )
        self._snapshot_lock = self._context.Lock()
        self._snapshot_sequence = self._context.RawValue("Q", 0)
        self._presented_sequence = self._context.RawValue("Q", 0)
        self._status_queue = self._context.Queue(maxsize=1)
        self._command_queue = self._context.Queue(maxsize=8)
        self._key_queue = self._context.Queue(maxsize=64)
        self._stop_event = self._context.Event()
        self._ready_event = self._context.Event()
        self._error_receiver, error_sender = self._context.Pipe(duplex=False)
        self._process = self._context.Process(
            target=_dashboard_process_main,
            args=(
                (int(window_size[0]), int(window_size[1])),
                float(render_fps),
                str(title),
                self._wrist_buffer,
                self._base_buffer,
                self._touch_buffer,
                self._scalar_buffer,
                self._validity_buffer,
                self._snapshot_lock,
                self._snapshot_sequence,
                self._presented_sequence,
                self._status_queue,
                self._command_queue,
                self._key_queue,
                self._stop_event,
                self._ready_event,
                error_sender,
            ),
            name="teleop-dashboard",
            daemon=True,
        )
        self._process.start()
        error_sender.close()

        if not self._ready_event.wait(timeout=float(startup_timeout)):
            self.close()
            raise RuntimeError(
                "统一 Pygame 仪表盘进程启动超时；请检查桌面会话和 SDL 配置"
            )
        self._ensure_healthy()

    @property
    def pid(self) -> Optional[int]:
        return self._process.pid

    @property
    def dropped_visual_updates(self) -> int:
        return int(self._dropped_visual_updates)

    @property
    def last_publish_duration_ms(self) -> float:
        return float(self._last_publish_duration_ms)

    @property
    def max_publish_duration_ms(self) -> float:
        return float(self._max_publish_duration_ms)

    @property
    def published_sequence(self) -> int:
        return int(self._snapshot_sequence.value)

    @property
    def presented_sequence(self) -> int:
        return int(self._presented_sequence.value)

    def _worker_error(self) -> Optional[str]:
        if self._error_receiver.poll():
            try:
                return str(self._error_receiver.recv())
            except EOFError:
                return "仪表盘错误通道意外关闭"
        return None

    def _ensure_healthy(self) -> None:
        if self._closed:
            return
        error = self._worker_error()
        if error is not None:
            raise RuntimeError(f"统一 Pygame 仪表盘进程异常：\n{error}")
        if not self._process.is_alive():
            raise RuntimeError(
                "统一 Pygame 仪表盘进程已意外退出："
                f"exitcode={self._process.exitcode}"
            )

    @staticmethod
    def _copy_camera(target: np.ndarray, value: Any) -> bool:
        try:
            frame = np.asarray(value)
        except (TypeError, ValueError):
            return False
        if frame.shape != DASHBOARD_CAMERA_SHAPE or frame.dtype != np.uint8:
            return False
        np.copyto(target, frame, casting="no")
        return True

    @staticmethod
    def _copy_touch(target: np.ndarray, value: Any) -> bool:
        try:
            touch = np.asarray(value, dtype=np.float32)
        except (TypeError, ValueError):
            return False
        if touch.shape != DASHBOARD_TOUCH_SHAPE:
            return False
        np.copyto(target, touch)
        return True

    def render(
        self,
        observation: Optional[Mapping[str, Any]],
        status: Optional[Mapping[str, Any]] = None,
        *,
        force: bool = False,
    ) -> bool:
        """Publish the latest snapshot without waiting for Pygame rendering."""

        if self._closed:
            return False
        self._ensure_healthy()
        now = time.monotonic()
        if not force and now < self._next_publish_monotonic:
            return False
        while self._next_publish_monotonic <= now:
            self._next_publish_monotonic += self._render_period

        started = time.perf_counter()
        source = observation or {}
        published = self._snapshot_lock.acquire(block=False)
        if published:
            try:
                self._shared_validity[0] = self._copy_camera(
                    self._shared_wrist,
                    source.get("wrist_rgb"),
                )
                self._shared_validity[1] = self._copy_camera(
                    self._shared_base,
                    source.get("base_rgb"),
                )
                self._shared_validity[2] = self._copy_touch(
                    self._shared_touch,
                    source.get("hand_touch"),
                )
                for index, key in enumerate(DASHBOARD_OBSERVATION_SCALARS):
                    value = _scalar(source, key)
                    self._shared_validity[3 + index] = value is not None
                    if value is not None:
                        self._shared_scalars[index] = value
                self._snapshot_sequence.value += 1
            finally:
                self._snapshot_lock.release()
        else:
            self._dropped_visual_updates += 1

        if not _put_latest(self._status_queue, dict(status or {})):
            self._dropped_visual_updates += 1

        duration_ms = (time.perf_counter() - started) * 1000.0
        self._last_publish_duration_ms = duration_ms
        self._max_publish_duration_ms = max(
            self._max_publish_duration_ms,
            duration_ms,
        )
        return published

    def get_pressed(self) -> list[int]:
        """Return pending Pygame key events produced by the render process."""

        if self._closed:
            return []
        self._ensure_healthy()
        pressed: list[int] = []
        while True:
            try:
                pressed.append(int(self._key_queue.get_nowait()))
            except Empty:
                return pressed

    def show_notice(
        self,
        message: str,
        color: tuple[int, int, int] = AMBER,
    ) -> None:
        if self._closed:
            return
        self._ensure_healthy()
        command = (
            "show_notice",
            str(message),
            tuple(int(value) for value in color),
        )
        if not _put_latest(self._command_queue, command):
            self._dropped_visual_updates += 1

    def clear_notice(self) -> None:
        if self._closed:
            return
        self._ensure_healthy()
        if not _put_latest(self._command_queue, ("clear_notice",)):
            self._dropped_visual_updates += 1

    def wait_until_presented(self, sequence: int, timeout: float = 2.0) -> bool:
        """Wait only in tests/startup diagnostics, never in the control loop."""

        deadline = time.monotonic() + max(0.0, float(timeout))
        while time.monotonic() < deadline:
            self._ensure_healthy()
            if self.presented_sequence >= int(sequence):
                return True
            time.sleep(0.005)
        return self.presented_sequence >= int(sequence)

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._stop_event.set()
        if self._process.is_alive():
            self._process.join(timeout=2.0)
        if self._process.is_alive():
            self._process.terminate()
            self._process.join(timeout=1.0)
        try:
            self._error_receiver.close()
        except OSError:
            pass
        for message_queue in (
            self._status_queue,
            self._command_queue,
            self._key_queue,
        ):
            message_queue.close()
            message_queue.cancel_join_thread()
