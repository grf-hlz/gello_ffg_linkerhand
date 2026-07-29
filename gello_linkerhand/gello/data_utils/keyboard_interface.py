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

KEY_START = pygame.K_s
KEY_CONTINUE = pygame.K_c
KEY_QUIT_RECORDING = pygame.K_q
KEY_QUIT_PROGRAM = pygame.K_ESCAPE
KEY_RESET_ARM = pygame.K_SPACE


class KBReset:
    def __init__(self):
        pygame.init()
        self._screen = pygame.display.set_mode((800, 800))
        self._set_color(NORMAL)
        self._saved = False
        self._reset_arm_requested = False
        self._closed = False

    def update(self) -> str:
        pressed_last = self._get_pressed()

        # Space：独立于录制状态锁存一次 UR5 回位请求。控制循环读取后清除。
        if KEY_RESET_ARM in pressed_last:
            self._reset_arm_requested = True

        # Esc：退出整个程序（优先级最高）
        if KEY_QUIT_PROGRAM in pressed_last:
            self._saved = False
            return "quit"

        # Q：停止当前录制，回到待机状态
        if KEY_QUIT_RECORDING in pressed_last:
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
