import warnings

# pygame 2.6.1 still imports pkg_resources internally. Suppress only that
# third-party deprecation warning so actual teleoperation errors remain clear.
with warnings.catch_warnings():
    warnings.filterwarnings(
        "ignore",
        message=r"pkg_resources is deprecated as an API.*",
        category=UserWarning,
    )
    import pygame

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
    def __init__(self):
        pygame.init()
        self._screen = pygame.display.set_mode((800, 800))
        self._set_color(NORMAL)
        self._saved = False
        self._episode_review_enabled = False
        self._awaiting_episode_decision = False
        self._reset_arm_requested = False
        self._closed = False

    def enable_episode_review(self) -> None:
        """Enable the LeRobot Q -> K/D confirmation workflow."""

        self._episode_review_enabled = True

    def update(self) -> str:
        pressed_last = self._get_pressed()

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

    def _get_pressed(self):
        pressed = []
        pygame.event.pump()
        for event in pygame.event.get():
            if event.type == pygame.KEYDOWN:
                pressed.append(event.key)
        return pressed

    def _set_color(self, color):
        self._screen.fill(color)
        pygame.display.flip()

    def close(self) -> None:
        if self._closed:
            return
        pygame.display.quit()
        self._closed = True


def main():
    kb = KBReset()
    while True:
        state = kb.update()
        if state == "start":
            print("start")


if __name__ == "__main__":
    main()
