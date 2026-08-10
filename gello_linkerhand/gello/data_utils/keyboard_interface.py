import time
from typing import Any, Mapping, Optional, Sequence

from gello.data_utils.teleop_dashboard import (
    DEFAULT_RENDER_FPS,
    DEFAULT_WINDOW_SIZE,
    TeleopDashboardProcess,
    pygame,
)

NORMAL = (128, 128, 128)
RED = (255, 0, 0)
GREEN = (0, 255, 0)
REVIEW = (255, 165, 0)

KEY_START = pygame.K_s
KEY_CONTINUE = pygame.K_c
KEY_QUIT_RECORDING = pygame.K_q
KEY_KEEP_EPISODE = pygame.K_k
KEY_DELETE_EPISODE = pygame.K_d
KEY_QUIT_PROGRAM = pygame.K_ESCAPE
KEY_RESET_ARM = pygame.K_SPACE


class KBReset:
    """Keyboard state machine backed by the unified teleoperation dashboard."""

    def __init__(
        self,
        window_size: Sequence[int] = DEFAULT_WINDOW_SIZE,
        dashboard_fps: float = DEFAULT_RENDER_FPS,
        title: str = "GELLO · Linker Hand Teleoperation",
    ):
        self._dashboard = TeleopDashboardProcess(
            window_size=window_size,
            render_fps=dashboard_fps,
            title=title,
        )
        self._set_color(NORMAL)
        self._saved = False
        self._episode_review_enabled = False
        self._awaiting_episode_decision = False
        self._reset_arm_requested = False
        self._last_key: Optional[str] = None
        self._last_key_monotonic: Optional[float] = None
        self._dashboard_notice_warning_printed = False
        self._closed = False

    def enable_episode_review(self) -> None:
        """Enable the LeRobot Q -> K/D confirmation workflow."""

        self._episode_review_enabled = True

    def update(self) -> str:
        pressed_last = self._get_pressed()
        self._remember_pressed(pressed_last)

        # Space：独立于录制状态锁存一次 UR5 回位请求。控制循环读取后清除。
        if KEY_RESET_ARM in pressed_last:
            self._reset_arm_requested = True

        # Esc：退出整个程序（优先级最高）
        if KEY_QUIT_PROGRAM in pressed_last:
            self._saved = False
            self._awaiting_episode_decision = False
            return "quit"

        if self._awaiting_episode_decision:
            if KEY_KEEP_EPISODE in pressed_last:
                self._awaiting_episode_decision = False
                self._set_color(NORMAL)
                return "keep_episode"
            if KEY_DELETE_EPISODE in pressed_last:
                self._awaiting_episode_decision = False
                self._set_color(RED)
                return "delete_episode"
            if KEY_START in pressed_last:
                # Let LeRobot print its explicit "decide first" reminder,
                # but do not re-enter the continuous save state.
                return "start"
            return "normal"

        # Q：停止当前录制，等待用户保留或删除当前 Episode。
        if KEY_QUIT_RECORDING in pressed_last:
            if self._episode_review_enabled and self._saved:
                self._awaiting_episode_decision = True
                self._set_color(REVIEW)
            else:
                self._set_color(RED)
            self._saved = False
            return "normal"

        if self._saved:
            return "save"

        # S：开始录制一个新 Episode
        if KEY_START in pressed_last:
            self._set_color(GREEN)
            self._saved = True
            return "start"

        self._set_color(NORMAL)
        return "normal"

    def consume_reset_arm_request(self) -> bool:
        """Return and clear the pending Space-key arm reset request."""

        requested = self._reset_arm_requested
        self._reset_arm_requested = False
        return requested

    @property
    def dashboard_pid(self) -> Optional[int]:
        dashboard = getattr(self, "_dashboard", None)
        return None if dashboard is None else dashboard.pid

    @property
    def dashboard_max_publish_ms(self) -> float:
        dashboard = getattr(self, "_dashboard", None)
        return 0.0 if dashboard is None else dashboard.max_publish_duration_ms

    @property
    def dashboard_dropped_updates(self) -> int:
        dashboard = getattr(self, "_dashboard", None)
        return 0 if dashboard is None else dashboard.dropped_visual_updates

    def _get_pressed(self):
        dashboard = getattr(self, "_dashboard", None)
        if dashboard is None:
            return []
        return dashboard.get_pressed()

    def _set_color(self, color):
        # Kept as a compatibility hook for the original flat-color window.
        # The dashboard derives its actual colors from recorder/arm state.
        self._legacy_color = color

    def _remember_pressed(self, pressed: Sequence[int]) -> None:
        if not pressed:
            return
        key = pressed[-1]
        labels = {
            KEY_START: "S",
            KEY_CONTINUE: "C",
            KEY_QUIT_RECORDING: "Q",
            KEY_KEEP_EPISODE: "K",
            KEY_DELETE_EPISODE: "D",
            KEY_QUIT_PROGRAM: "ESC",
            KEY_RESET_ARM: "SPACE",
        }
        self._last_key = labels.get(key, pygame.key.name(key).upper())
        self._last_key_monotonic = time.monotonic()

    def render(
        self,
        observation: Optional[Mapping[str, Any]],
        *,
        recorder_status: Optional[Mapping[str, Any]] = None,
        arm_mode: Optional[str] = None,
        task_name: Optional[str] = None,
        runtime_seconds: Optional[float] = None,
        force: bool = False,
    ) -> None:
        """Render the latest read-only control-loop snapshot."""

        dashboard = getattr(self, "_dashboard", None)
        if dashboard is None or self._closed:
            return
        if self._awaiting_episode_decision:
            fallback_recorder_mode = "review"
        elif self._saved:
            fallback_recorder_mode = "recording"
        else:
            fallback_recorder_mode = "idle"
        status = {
            "recorder_mode": fallback_recorder_mode,
            "arm_mode": arm_mode or "unavailable",
            "task_name": task_name or "Teleoperation",
            "runtime_seconds": runtime_seconds,
            "last_key": getattr(self, "_last_key", None),
            "last_key_monotonic": getattr(
                self,
                "_last_key_monotonic",
                None,
            ),
        }
        if recorder_status is not None:
            status.update(dict(recorder_status))
        dashboard.render(observation, status, force=force)

    def show_notice(self, message: str) -> None:
        dashboard = getattr(self, "_dashboard", None)
        if dashboard is not None and not self._closed:
            try:
                dashboard.show_notice(message)
            except RuntimeError as exc:
                self._warn_notice_failure(exc)

    def clear_notice(self) -> None:
        dashboard = getattr(self, "_dashboard", None)
        if dashboard is not None:
            try:
                dashboard.clear_notice()
            except RuntimeError as exc:
                self._warn_notice_failure(exc)

    def _warn_notice_failure(self, exc: RuntimeError) -> None:
        # A visualization failure must never prevent K/Esc from saving or
        # finalizing the dataset.  Normal update/render paths still raise so
        # teleoperation stops safely when its keyboard window is unavailable.
        if getattr(self, "_dashboard_notice_warning_printed", False):
            return
        print(
            "[dashboard] ⚠️ 无法更新保存提示，但数据保存流程继续："
            f"{exc}"
        )
        self._dashboard_notice_warning_printed = True

    def close(self) -> None:
        if self._closed:
            return
        dashboard = getattr(self, "_dashboard", None)
        if dashboard is not None:
            max_publish_ms = dashboard.max_publish_duration_ms
            dropped_updates = dashboard.dropped_visual_updates
            dashboard.close()
            print(
                "[dashboard] 独立渲染进程已关闭；"
                f"主循环最慢快照发布 {max_publish_ms:.3f} ms，"
                f"丢弃可视化更新 {dropped_updates} 次"
                "（不影响控制与 LeRobot 数据帧）。"
            )
        else:
            pygame.display.quit()
        self._closed = True


def main():
    kb = KBReset()
    try:
        while True:
            state = kb.update()
            kb.render({})
            if state == "start":
                print("start")
            elif state == "quit":
                break
    finally:
        kb.close()


if __name__ == "__main__":
    main()
