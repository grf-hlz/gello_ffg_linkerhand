"""UR5-CB3 + Linker Hand O6 融合遥操 / 数据采集主控入口。

leader（遥操端）= GELLO 主臂(6 维 + 夹爪安全按钮, 控制 UR5)
                  + FFG 力反馈手套(6 维, 控制 O6 灵巧手)
follower         = URWithHandRobot(12 维), 由 experiments/launch_nodes.py --robot ur_linkerhand 提供

数据流总览见 integration_summary.md。本脚本运行在 conda `gello_ffg_linkerhand` 环境。

典型用法::

    # (前置) ROS 2 下启动 FFG、O6 驱动与 ros2_hand_bridge.py；Conda 下启动相机
    # 终端C: python experiments/launch_nodes.py --robot ur_linkerhand --robot-ip 192.168.1.10
    # 终端D(本脚本):
    python experiments/run_teleop_linkerhand.py \
        --gello-port /dev/serial/by-id/usb-FTDI_..._FTBTJFYI-if00-port0 \
        --use-save-interface --task-name "pick up the cube"
"""

import os
import sys

# 确保优先加载本目录（gello_linkerhand）的 gello 包，避免命中环境中可能
# 残留的旧版 editable 安装。
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import glob
import time
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np
import tyro

from gello.agents.agent import DummyAgent
from gello.agents.ffg_glove_agent import (
    CombinedArmHandAgent,
    FFGGloveAgent,
)
from gello.env import RobotEnv
from gello.hand_io import DEFAULT_BRIDGE_HOST, DEFAULT_GLOVE_PORT, O6_SAFE_OPEN
from gello.utils.touch_visualizer import (
    TouchVisualizerProcess,
    resolve_ros2_hand_setup,
)
from gello.utils.arm_safety import DEFAULT_ARM_MAX_STEP_RAD
from gello.zmq_core.robot_node import ZMQClientRobot
from gello.zmq_core.camera_node import ZMQClientCamera

ARM_DOFS = 6
HAND_DOFS = 6
TOTAL_DOFS = ARM_DOFS + HAND_DOFS  # 12


@dataclass
class Args:
    # follower 服务（launch_nodes.py --robot ur_linkerhand）
    robot_port: int = 6001
    hostname: str = "127.0.0.1"
    # 相机（与 launch_camera_nodes.py 硬编码一致：5000=wrist/D415, 5001=base/D435）
    wrist_camera_port: int = 5000
    base_camera_port: int = 5001
    hz: int = 100

    # GELLO 主臂（六关节控制 UR5；夹爪仅作为暂停/恢复安全按钮）
    gello_port: Optional[str] = None
    start_joints: Optional[Tuple[float, ...]] = None  # UR 6 维, 用于 GELLO 偏移对齐

    # FFG 手套（经 ros2_hand_bridge.py 转发的 ZMQ）
    glove_host: str = DEFAULT_BRIDGE_HOST
    glove_port: int = DEFAULT_GLOVE_PORT
    startup_timeout: float = 10.0
    allow_unready: bool = False

    # 数据采集
    use_save_interface: bool = False
    repo_id: str = "local/ur5_linkerhand_matrix_touch_dataset"
    fps: int = 30
    # 两路相机各 4 个线程，避免 PNG 压缩/写盘阻塞采集主循环；0 为同步写入
    image_writer_threads: int = 8
    task_name: str = "UR5 + LinkerHand O6 Teleoperation Task"
    no_touch: bool = False  # 关闭 (5,10,4) 矩阵触觉采集
    # 默认关闭；仅显式传 --touch-visualizer 且真实采集触觉时启动
    touch_visualizer: bool = False
    # 默认自动寻找同级 ros2_hand_ws/install/setup.bash
    touch_visualizer_setup: Optional[str] = None

    # UR5 安全回位：每个 100 Hz 控制周期的单关节最大目标变化
    arm_reset_max_step_rad: float = DEFAULT_ARM_MAX_STEP_RAD

    mock: bool = False

    def __post_init__(self):
        if self.start_joints is not None:
            self.start_joints = np.array(self.start_joints)
        if self.arm_reset_max_step_rad <= 0:
            raise ValueError("--arm-reset-max-step-rad 必须大于 0")
        if self.image_writer_threads < 0:
            raise ValueError("--image-writer-threads 不能小于 0")


def _build_arm_agent(args: Args):
    """构造控制 UR5 的 GELLO 主臂 Agent（去掉夹爪维，输出 6 维）。"""
    if args.mock:
        print("[run_teleop] ⚠️ mock: 机械臂 leader 用 DummyAgent(6)")
        return DummyAgent(ARM_DOFS)

    from gello.agents.gello_agent import (
        GelloArmButtonAgent,
        GelloAgent,
        PORT_CONFIG_MAP,
    )

    gello_port = args.gello_port
    if gello_port is None:
        usb_ports = glob.glob("/dev/serial/by-id/*")
        assert usb_ports, "未发现 GELLO 串口, 请用 --gello-port 指定"
        gello_port = usb_ports[0]
        print(f"[run_teleop] 自动选用 GELLO 端口: {gello_port}")

    assert gello_port in PORT_CONFIG_MAP, (
        f"端口 {gello_port} 不在 PORT_CONFIG_MAP 中, 请在 gello/agents/gello_agent.py 补充标定配置"
    )
    base = PORT_CONFIG_MAP[gello_port]
    if base.gripper_config is None:
        raise ValueError(
            f"端口 {gello_port} 没有 gripper_config，无法启用 UR5 暂停安全按钮"
        )

    print(
        "[run_teleop] GELLO 通信隔离："
        f"六轴 IDs={tuple(base.joint_ids)} 使用 30 Hz 位置专用读取；"
        f"夹爪 ID={base.gripper_config[0]} 使用 10 Hz 独立容错读取。"
    )
    # 夹爪闭合沿产生安全切换事件；GelloArmButtonAgent 对
    # CombinedArmHandAgent 仍只输出前六维机械臂目标。
    return GelloArmButtonAgent(
        GelloAgent(
            port=gello_port,
            dynamixel_config=base,
            start_joints=args.start_joints,
            gripper_read_optional=True,
        )
    )


class _MockHandAgent:
    def act(self, obs):
        del obs
        return np.asarray(O6_SAFE_OPEN, dtype=np.float64)


def _wait_for_ros2_inputs(
    env: RobotEnv,
    hand_agent: FFGGloveAgent,
    timeout: float,
    require_touch: bool,
) -> bool:
    """Wait for control inputs and, when recording, fresh matrix-touch data."""

    deadline = time.monotonic() + max(0.0, timeout)
    glove_ready = False
    hand_ready = False
    touch_ready = not require_touch
    expected = "FFG 命令、O6 实际状态"
    if require_touch:
        expected += "与 matrix_touch 触觉"
    print(f"[run_teleop] 等待 ROS 2：{expected} ...")
    while time.monotonic() < deadline:
        glove_ready = hand_agent.is_ready()
        # Read the follower directly so a not-yet-started camera cannot hide a
        # ROS hand readiness error behind a blocking camera request.
        obs = env.robot().get_observations()
        ready_value = np.asarray(obs.get("hand_bridge_ready", [0.0])).reshape(-1)
        hand_ready = bool(ready_value.size and ready_value[0] > 0.5)
        if require_touch:
            touch_value = np.asarray(obs.get("hand_touch_ready", [0.0])).reshape(-1)
            touch_ready = bool(touch_value.size and touch_value[0] > 0.5)
        if glove_ready and hand_ready and touch_ready:
            print("[run_teleop] ROS 2 输入就绪。")
            return True
        time.sleep(0.1)

    missing = []
    if not glove_ready:
        missing.append("FFG retarget 命令")
    if not hand_ready:
        missing.append("O6 实际状态")
    if require_touch and not touch_ready:
        missing.append("O6 matrix_touch 触觉")
    print(
        "[run_teleop] ROS 2 启动检查失败，未收到: "
        + "、".join(missing)
        + "。请检查三个 ROS 2 进程及 topic remap。"
    )
    return False


def _move_arm_to_start(
    env: RobotEnv,
    agent,
    max_delta_per_step: float = 0.01,
    max_start_error: float = 0.5,
):
    """仅对机械臂(前 6 维)做渐进对齐到 GELLO 当前位姿；灵巧手实时跟随手套。

    灵巧手维度是 0~255 电机值, delta 天然很大, 不能套用机械臂的安全阈值,
    因此启动安全检查只针对前 6 维机械臂。
    """
    print("[run_teleop] 机械臂移动到 GELLO 起始位姿 ...")
    obs = env.get_obs()
    cur = obs["joint_positions"]
    start_action = agent.act(obs)

    arm_delta = np.abs(start_action[:ARM_DOFS] - cur[:ARM_DOFS])
    max_error = float(arm_delta.max())
    print(
        "[run_teleop] UR 当前关节:    "
        + np.array2string(cur[:ARM_DOFS], precision=3)
    )
    print(
        "[run_teleop] GELLO 目标关节: "
        + np.array2string(start_action[:ARM_DOFS], precision=3)
    )
    if max_error > max_start_error:
        idx = int(np.argmax(arm_delta))
        print(
            f"[run_teleop] ❌ 机械臂关节[{idx}] 起始偏差过大 ({arm_delta[idx]:.3f} rad)。\n"
            f"  安全上限为 {max_start_error:.3f} rad。请把 GELLO 主臂摆到与 "
            "UR5 当前姿态接近的位置后重试。"
        )
        return False

    steps = max(int(np.ceil(max_error / max_delta_per_step)), 1)
    trajectory = np.linspace(
        cur[:ARM_DOFS], start_action[:ARM_DOFS], steps + 1
    )[1:]
    for arm_target in trajectory:
        live = agent.act(env.get_obs())  # 持续读取, 灵巧手跟手套实时值
        action = np.concatenate([arm_target, live[ARM_DOFS:]])
        env.step(action)
        time.sleep(0.01)
    return True


def main(args: Args):
    keyboard_interface = None
    save_interface = None
    touch_visualizer = None

    # follower（UR5+O6）与相机客户端
    if args.mock:
        from gello.robots.robot import PrintRobot

        robot_client = PrintRobot(TOTAL_DOFS, dont_print=True)
        camera_clients = {}
    else:
        camera_clients = {
            "wrist": ZMQClientCamera(
                port=args.wrist_camera_port,
                host=args.hostname,
                include_depth=False,
                wait_for_new_frame=False,
            ),
            "base": ZMQClientCamera(
                port=args.base_camera_port,
                host=args.hostname,
                include_depth=False,
                wait_for_new_frame=False,
            ),
        }
        robot_client = ZMQClientRobot(port=args.robot_port, host=args.hostname)

    env = RobotEnv(robot_client, control_rate_hz=args.hz, camera_dict=camera_clients)
    if camera_clients:
        print(
            "[run_teleop] wrist/base 后台相机缓存并行读取已启用；"
            "采集主控仅传输 RGB，重复轮询不重复传输图像。"
        )

    arm_agent = _build_arm_agent(args)
    hand_agent = (
        _MockHandAgent()
        if args.mock
        else FFGGloveAgent(host=args.glove_host, port=args.glove_port)
    )
    agent = CombinedArmHandAgent(arm_agent, hand_agent)

    try:
        if (
            args.use_save_interface
            and not args.no_touch
            and args.touch_visualizer
            and not args.mock
        ):
            try:
                visualizer_setup = resolve_ros2_hand_setup(
                    args.touch_visualizer_setup
                )
                touch_visualizer = TouchVisualizerProcess(
                    setup_path=visualizer_setup,
                    hand_type="right",
                )
                print(
                    "[run_teleop] 启动右手矩阵触觉可视化 "
                    "（只读 pressure_diagram）..."
                )
                touch_visualizer.start()
                print(
                    "[run_teleop] 触觉可视化已启动；"
                    "该窗口不发布灵巧手控制命令。"
                )
            except Exception as exc:
                touch_visualizer = None
                print(
                    "[run_teleop] ⚠️ 触觉可视化启动失败，"
                    f"采集/遥操主流程继续运行: {exc}"
                )

        if not args.mock:
            ready = _wait_for_ros2_inputs(
                env,
                hand_agent,
                args.startup_timeout,
                require_touch=args.use_save_interface and not args.no_touch,
            )
            if not ready and not args.allow_unready:
                return
            if not ready:
                print("[run_teleop] 警告：按 --allow-unready 继续，当前仅适合诊断。")

        print("[run_teleop] 读取两路相机与 follower 初始观测 ...")
        initial_obs = env.get_obs()
        print("[run_teleop] 初始观测就绪，校验 12 维控制链路 ...")
        probe = agent.act(initial_obs)
        robot_dofs = env.robot().num_dofs()
        if len(probe) != TOTAL_DOFS or robot_dofs != TOTAL_DOFS:
            raise ValueError(
                f"维度不一致: agent={len(probe)}, robot={robot_dofs}, 期望 {TOTAL_DOFS}"
            )

        if not args.mock and not _move_arm_to_start(env, agent):
            return

        from gello.data_utils.keyboard_interface import KBReset
        from gello.utils.arm_safety import ArmSafetyController

        keyboard_interface = KBReset()
        arm_safety_controller = ArmSafetyController(
            max_step_rad=args.arm_reset_max_step_rad
        )
        print(
            "[run_teleop] 安全控制已启用（初始状态：FOLLOWING）：\n"
            "  GELLO 夹爪第一次按下：UR5 原地暂停\n"
            "  GELLO 夹爪再次按下：UR5 先回安全姿态，再限速恢复跟随\n"
            "  Space：任何状态下回安全姿态，并保持暂停\n"
            f"  回位/衔接限幅：{args.arm_reset_max_step_rad:.3f} rad/周期"
            f"（{args.hz} Hz 下理论上限约 "
            f"{args.arm_reset_max_step_rad * args.hz:.2f} rad/s）"
        )

        if args.use_save_interface:
            from gello.utils.control_utils import LeRobotSaveInterface

            save_interface = LeRobotSaveInterface(
                repo_id=args.repo_id,
                fps=args.fps,
                task_name=args.task_name,
                collect_touch=not args.no_touch,
                kb_interface=keyboard_interface,
                image_writer_threads=args.image_writer_threads,
                require_camera_frame_metadata=True,
            )

        from gello.utils.control_utils import run_control_loop

        run_control_loop(
            env,
            agent,
            save_interface,
            use_colors=True,
            keyboard_interface=keyboard_interface,
            arm_safety_controller=arm_safety_controller,
            arm_toggle_source=getattr(
                arm_agent, "consume_gripper_press", None
            ),
        )
    except Exception as exc:
        print(f"\n[run_teleop] ❌ 遥操已安全停止: {exc}")
        raise
    finally:
        try:
            if save_interface is not None:
                save_interface.close()
            if keyboard_interface is not None:
                keyboard_interface.close()
            agent.close()
            env.close()
            close_robot = getattr(robot_client, "close", None)
            if close_robot is not None:
                close_robot()
            for camera in camera_clients.values():
                close_camera = getattr(camera, "close", None)
                if close_camera is not None:
                    close_camera()
        finally:
            if touch_visualizer is not None:
                touch_visualizer.close()


if __name__ == "__main__":
    main(tyro.cli(Args))
