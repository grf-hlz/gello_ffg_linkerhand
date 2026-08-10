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
        --gello-port /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAOEW7T-if00-port0 \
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
from gello.utils.arm_safety import DEFAULT_ARM_MAX_STEP_RAD
from gello.zmq_core.camera_node import ZMQClientCamera
from gello.zmq_core.robot_node import ZMQClientRobot

ARM_DOFS = 6
HAND_DOFS = 6
TOTAL_DOFS = ARM_DOFS + HAND_DOFS  # 12
DEFAULT_STARTUP_ARM_SPEED_RAD_S = 0.5
DEFAULT_STARTUP_ARM_ACCELERATION_RAD_S2 = 1.0
MAX_STARTUP_ARM_SPEED_RAD_S = 1.0
MAX_STARTUP_ARM_ACCELERATION_RAD_S2 = 2.0
STARTUP_ARM_COMPLETION_TOLERANCE_RAD = 0.03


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
    # 显式传入时，先让 UR5 moveJ 到这 6 个关节角，再用于 GELLO 偏移对齐。
    start_joints: Optional[Tuple[float, ...]] = None
    # 启动 moveJ 默认约 28.6 deg/s，属于兼顾效率与安全余量的中等速度。
    startup_arm_speed_rad_s: float = DEFAULT_STARTUP_ARM_SPEED_RAD_S
    startup_arm_acceleration_rad_s2: float = (
        DEFAULT_STARTUP_ARM_ACCELERATION_RAD_S2
    )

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
    # 兼容旧命令；触觉现在始终绘制在统一 Pygame 仪表盘中，不再启动 Qt 子窗口。
    touch_visualizer: bool = False
    # 已弃用，仅为旧命令行兼容保留。
    touch_visualizer_setup: Optional[str] = None
    # 统一 Pygame 仪表盘刷新率；不改变控制频率或 LeRobot fps。
    dashboard_fps: float = 30.0

    # UR5 安全回位：每个 100 Hz 控制周期的单关节最大目标变化
    arm_reset_max_step_rad: float = DEFAULT_ARM_MAX_STEP_RAD

    mock: bool = False

    def __post_init__(self):
        if self.start_joints is not None:
            self.start_joints = np.asarray(self.start_joints, dtype=np.float64)
            if self.start_joints.shape != (ARM_DOFS,):
                raise ValueError(
                    f"--start-joints 必须恰好包含 {ARM_DOFS} 个关节角"
                )
            if not np.isfinite(self.start_joints).all():
                raise ValueError("--start-joints 不能包含 NaN/Inf")
        if not (
            0 < self.startup_arm_speed_rad_s <= MAX_STARTUP_ARM_SPEED_RAD_S
        ):
            raise ValueError(
                "--startup-arm-speed-rad-s 必须在 (0, "
                f"{MAX_STARTUP_ARM_SPEED_RAD_S}] 范围内"
            )
        if not (
            0
            < self.startup_arm_acceleration_rad_s2
            <= MAX_STARTUP_ARM_ACCELERATION_RAD_S2
        ):
            raise ValueError(
                "--startup-arm-acceleration-rad-s2 必须在 (0, "
                f"{MAX_STARTUP_ARM_ACCELERATION_RAD_S2}] 范围内"
            )
        if self.arm_reset_max_step_rad <= 0:
            raise ValueError("--arm-reset-max-step-rad 必须大于 0")
        if self.image_writer_threads < 0:
            raise ValueError("--image-writer-threads 不能小于 0")
        if self.dashboard_fps <= 0:
            raise ValueError("--dashboard-fps 必须大于 0")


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


def _move_ur5_to_configured_start(
    robot,
    start_joints: Optional[np.ndarray],
    *,
    speed_rad_s: float,
    acceleration_rad_s2: float,
    completion_tolerance_rad: float = STARTUP_ARM_COMPLETION_TOLERANCE_RAD,
) -> Optional[np.ndarray]:
    """Run the first hardware action: a blocking UR-only moveJ to start."""

    if start_joints is None:
        print(
            "[run_teleop] ℹ️ 未传 --start-joints，跳过 UR5 自动启动回位。"
        )
        return None

    target = np.asarray(start_joints, dtype=np.float64).reshape(-1)
    move_arm = getattr(robot, "move_arm_to_joint_state", None)
    if not callable(move_arm):
        raise RuntimeError(
            "当前 follower 不支持启动回位；请先重启更新后的 "
            "experiments/launch_nodes.py --robot ur_linkerhand"
        )

    print(
        "[run_teleop] UR5 启动第一步：先移动到 --start-joints；"
        "此时尚未初始化相机、GELLO、FFG 或数据集。"
    )
    print(
        "[run_teleop] UR5 moveJ 目标: "
        + np.array2string(target, precision=3)
    )
    print(
        f"[run_teleop] UR5 moveJ 中等速度: {speed_rad_s:.3f} rad/s，"
        f"加速度: {acceleration_rad_s2:.3f} rad/s²"
    )
    started = time.monotonic()
    actual = np.asarray(
        move_arm(
            target,
            speed_rad_s=speed_rad_s,
            acceleration_rad_s2=acceleration_rad_s2,
        ),
        dtype=np.float64,
    ).reshape(-1)
    if actual.shape != (ARM_DOFS,) or not np.isfinite(actual).all():
        raise RuntimeError(f"UR5 启动回位返回非法关节状态: {actual}")

    max_error = float(np.max(np.abs(actual - target)))
    if max_error > completion_tolerance_rad:
        raise RuntimeError(
            "UR5 启动回位未到位："
            f"最大误差 {max_error:.4f} rad，"
            f"允许 {completion_tolerance_rad:.4f} rad"
        )
    print(
        f"[run_teleop] ✅ UR5 已到初始位置（{time.monotonic() - started:.2f} s，"
        f"最大误差 {max_error:.4f} rad）；继续初始化其余链路。"
    )
    return actual


def _align_arm_to_gello(
    env: RobotEnv,
    agent,
    max_delta_per_step: float = 0.01,
    max_start_error: float = 0.5,
):
    """仅对机械臂(前 6 维)做渐进对齐到 GELLO 当前位姿；灵巧手实时跟随手套。

    灵巧手维度是 0~255 电机值, delta 天然很大, 不能套用机械臂的安全阈值,
    因此启动安全检查只针对前 6 维机械臂。
    """
    print("[run_teleop] 校验并微调 UR5 与 GELLO 起始目标 ...")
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

    # follower（UR5+O6）与相机客户端
    if args.mock:
        from gello.robots.robot import PrintRobot

        robot_client = PrintRobot(TOTAL_DOFS, dont_print=True)
        camera_clients = {}
    else:
        # The first request sent to any hardware service is deliberately the
        # UR-only blocking move.  Cameras, GELLO, FFG, and datasets are created
        # only after the arm is confirmed at --start-joints.
        robot_client = ZMQClientRobot(port=args.robot_port, host=args.hostname)
        try:
            _move_ur5_to_configured_start(
                robot_client,
                args.start_joints,
                speed_rad_s=args.startup_arm_speed_rad_s,
                acceleration_rad_s2=args.startup_arm_acceleration_rad_s2,
            )
        except Exception as exc:
            robot_client.close()
            print(f"[run_teleop] ❌ UR5 启动回位失败，未启动其余链路: {exc}")
            raise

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
        if args.touch_visualizer or args.touch_visualizer_setup is not None:
            print(
                "[run_teleop] ℹ️ --touch-visualizer/"
                "--touch-visualizer-setup 已弃用：触觉矩阵、wrist/base "
                "与键盘状态现在默认显示在同一个 Pygame 仪表盘中。"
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

        if not args.mock and not _align_arm_to_gello(env, agent):
            return

        from gello.data_utils.keyboard_interface import KBReset
        from gello.utils.arm_safety import ArmSafetyController

        keyboard_interface = KBReset(
            dashboard_fps=args.dashboard_fps,
            title="UR5 + Linker Hand O6 · Unified Teleoperation",
        )
        arm_safety_controller = ArmSafetyController(
            max_step_rad=args.arm_reset_max_step_rad
        )
        print(
            "[run_teleop] 统一 Pygame 可视化已启动："
            "wrist + base + Tactile matrix + Episode/录制/GELLO 状态；"
            f"独立渲染进程 PID={keyboard_interface.dashboard_pid}，"
            "GUI 慢帧不会阻塞控制或 LeRobot 采样。"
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

            keyboard_interface.show_notice(
                "OPENING OR CREATING LEROBOT DATASET…"
            )
            try:
                save_interface = LeRobotSaveInterface(
                    repo_id=args.repo_id,
                    fps=args.fps,
                    task_name=args.task_name,
                    collect_touch=not args.no_touch,
                    kb_interface=keyboard_interface,
                    image_writer_threads=args.image_writer_threads,
                    require_camera_frame_metadata=True,
                )
            finally:
                keyboard_interface.clear_notice()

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
        finally:
            try:
                if keyboard_interface is not None:
                    keyboard_interface.close()
            finally:
                agent.close()
                env.close()
                close_robot = getattr(robot_client, "close", None)
                if close_robot is not None:
                    close_robot()
                for camera in camera_clients.values():
                    close_camera = getattr(camera, "close", None)
                    if close_camera is not None:
                        close_camera()


if __name__ == "__main__":
    main(tyro.cli(Args))
