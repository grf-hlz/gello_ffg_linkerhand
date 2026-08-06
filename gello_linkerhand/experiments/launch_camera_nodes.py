#我们直接去掉了原始代码里那种不可靠的“自动按顺序分配”逻辑，改成了一个硬编码的字典 CAMERA_MAP。这样无论你插入 USB 的顺序是什么，D415 的画面永远只会推送到 5000 端口，D435 的画面永远只会推送到 5001 端口。你的数据采集也就绝对不会乱了。
from dataclasses import dataclass
from multiprocessing import Process
from pathlib import Path
import sys
import time

import tyro

# 机器上可能同时存在多个项目副本。直接运行 experiments/*.py 时，Python
# 的首个搜索目录是 experiments，而不是项目根目录；显式把当前脚本旁边的
# 项目根放到最前面，避免误导入其他副本或 editable install 中的 gello。
PROJECT_ROOT = Path(__file__).resolve().parents[1]
project_root_text = str(PROJECT_ROOT)
if not sys.path or sys.path[0] != project_root_text:
    sys.path.insert(0, project_root_text)

from gello.cameras.realsense_camera import RealSenseCamera
from gello.zmq_core import camera_node as camera_node_module
from gello.zmq_core.camera_node import (
    CAMERA_PROTOCOL_VERSION,
    ZMQServerCamera,
)

EXPECTED_CAMERA_NODE = (
    PROJECT_ROOT / "gello" / "zmq_core" / "camera_node.py"
).resolve()


@dataclass
class Args:
    # ⚠️ 强烈注意：原文件里写的是 128.32.175.167。
    # 除非这是你这台电脑的真实局域网IP，否则如果你是在本机运行，一定要改成 127.0.0.1 或者 0.0.0.0！
    hostname: str = "127.0.0.1"  # 强制绑定本地


def launch_server(port: int, camera_id: str, args: Args):
    # 这里传入具体的 Serial Number (camera_id) 让相机开启
    camera = RealSenseCamera(device_id=camera_id)
    server = None
    try:
        # Fail during startup rather than hanging the first teleoperation
        # observation when a USB device enumerates but produces no frames.
        image, depth = camera.read()
        print(
            f"Camera warmup passed for device {camera_id}: "
            f"rgb={image.shape}, depth={depth.shape}"
        )
        server = ZMQServerCamera(camera, port=port, host=args.hostname)
        print(f"Starting camera server on port {port} for device {camera_id}")
        server.serve()
    finally:
        if server is not None:
            server.close()
        else:
            camera.close()


def _verify_local_camera_protocol() -> None:
    loaded_camera_node = Path(camera_node_module.__file__).resolve()
    if loaded_camera_node != EXPECTED_CAMERA_NODE:
        raise RuntimeError(
            "相机 launcher 导入了错误项目的 camera_node：\n"
            f"  实际: {loaded_camera_node}\n"
            f"  期望: {EXPECTED_CAMERA_NODE}\n"
            "请使用当前项目的绝对路径重新启动。"
        )
    if CAMERA_PROTOCOL_VERSION != 2:
        raise RuntimeError(
            "相机协议版本不正确："
            f"期望 v2，实际 v{CAMERA_PROTOCOL_VERSION}"
        )
    print(
        "[launch_camera_nodes] camera protocol "
        f"v{CAMERA_PROTOCOL_VERSION}: {loaded_camera_node}",
        flush=True,
    )


def main(args):
    _verify_local_camera_protocol()
    # ==========================================
    # 在此硬编码你的设备号，彻底杜绝端口乱序！
    # ==========================================
    CAMERA_MAP = {
        "204222068556": 5000,  # 强制绑定给腕部 (wrist)
        "239122070951": 5001,  # 强制绑定给全局 (base)
    }

    camera_servers = []
    for camera_id, camera_port in CAMERA_MAP.items():
        camera_servers.append(
            Process(
                target=launch_server,
                args=(camera_port, camera_id, args),
                name=f"camera-{camera_id}-{camera_port}",
            )
        )

    try:
        for server in camera_servers:
            server.start()
        while True:
            stopped = [
                server
                for server in camera_servers
                if server.exitcode is not None
            ]
            if stopped:
                details = ", ".join(
                    f"{server.name}: exitcode={server.exitcode}" for server in stopped
                )
                raise RuntimeError(f"Camera server stopped unexpectedly: {details}")
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("Stopping camera servers...")
    finally:
        for server in camera_servers:
            if server.is_alive():
                server.terminate()
        for server in camera_servers:
            server.join(timeout=2.0)


if __name__ == "__main__":
    main(tyro.cli(Args))
