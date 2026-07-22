import os
import sys

# 优先加载本目录(gello_linkerhand)的 gello 包, 而非环境里已安装的 gello_software
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from dataclasses import dataclass
from pathlib import Path
import tyro

from gello.hand_io import (
    DEFAULT_BRIDGE_HOST,
    DEFAULT_HAND_COMMAND_PORT,
    DEFAULT_HAND_TELEMETRY_PORT,
)
from gello.robots.robot import BimanualRobot, PrintRobot
from gello.zmq_core.robot_node import ZMQServerRobot


@dataclass
class Args:
    robot: str = "xarm"
    robot_port: int = 6001
    hostname: str = "127.0.0.1"
    robot_ip: str = "192.168.1.10"
    # === UR5 + Linker Hand O6 ROS 2 bridge ===
    hand_bridge_host: str = DEFAULT_BRIDGE_HOST
    hand_telemetry_port: int = DEFAULT_HAND_TELEMETRY_PORT
    hand_command_port: int = DEFAULT_HAND_COMMAND_PORT
    hand_control_hz: float = 30.0
    hand_state_timeout: float = 1.0
    no_touch: bool = False
    mock: bool = False


def launch_robot_server(args: Args):
    port = args.robot_port
    if args.robot == "sim_ur":
        MENAGERIE_ROOT: Path = (
            Path(__file__).parent.parent / "third_party" / "mujoco_menagerie"
        )
        xml = MENAGERIE_ROOT / "universal_robots_ur5e" / "ur5e.xml"
        gripper_xml = MENAGERIE_ROOT / "robotiq_2f85" / "2f85.xml"
        from gello.robots.sim_robot import MujocoRobotServer

        server = MujocoRobotServer(
            xml_path=xml, gripper_xml_path=gripper_xml, port=port, host=args.hostname
        )
        server.serve()
    elif args.robot == "sim_yam":
        MENAGERIE_ROOT: Path = (
            Path(__file__).parent.parent / "third_party" / "mujoco_menagerie"
        )
        xml = MENAGERIE_ROOT / "i2rt_yam" / "yam.xml"
        from gello.robots.sim_robot import MujocoRobotServer

        server = MujocoRobotServer(
            xml_path=xml, gripper_xml_path=None, port=port, host=args.hostname
        )
        server.serve()
    elif args.robot == "sim_panda":
        from gello.robots.sim_robot import MujocoRobotServer

        MENAGERIE_ROOT: Path = (
            Path(__file__).parent.parent / "third_party" / "mujoco_menagerie"
        )
        xml = MENAGERIE_ROOT / "franka_emika_panda" / "panda.xml"
        gripper_xml = None
        server = MujocoRobotServer(
            xml_path=xml, gripper_xml_path=gripper_xml, port=port, host=args.hostname
        )
        server.serve()
    elif args.robot == "sim_xarm":
        from gello.robots.sim_robot import MujocoRobotServer

        MENAGERIE_ROOT: Path = (
            Path(__file__).parent.parent / "third_party" / "mujoco_menagerie"
        )
        xml = MENAGERIE_ROOT / "ufactory_xarm7" / "xarm7.xml"
        gripper_xml = None
        server = MujocoRobotServer(
            xml_path=xml, gripper_xml_path=gripper_xml, port=port, host=args.hostname
        )
        server.serve()

    else:
        if args.robot == "xarm":
            from gello.robots.xarm_robot import XArmRobot

            robot = XArmRobot(ip=args.robot_ip)
        elif args.robot == "ur":
            from gello.robots.ur import URRobot

            robot = URRobot(robot_ip=args.robot_ip)
        elif args.robot == "panda":
            from gello.robots.panda import PandaRobot

            robot = PandaRobot(robot_ip=args.robot_ip)
        elif args.robot == "bimanual_ur":
            from gello.robots.ur import URRobot

            # IP for the bimanual robot setup is hardcoded
            _robot_l = URRobot(robot_ip="192.168.2.10")
            _robot_r = URRobot(robot_ip="192.168.1.10")
            robot = BimanualRobot(_robot_l, _robot_r)
        elif args.robot == "ur_linkerhand":
            # UR5-CB3 stays local; O6 I/O is delegated to ros2_hand_ws.
            from gello.robots.ur_with_hand import URWithHandRobot

            robot = URWithHandRobot(
                robot_ip=args.robot_ip,
                hand_bridge_host=args.hand_bridge_host,
                hand_telemetry_port=args.hand_telemetry_port,
                hand_command_port=args.hand_command_port,
                hand_control_hz=args.hand_control_hz,
                hand_state_timeout=args.hand_state_timeout,
                collect_touch=not args.no_touch,
                mock=args.mock,
            )
        elif args.robot == "yam":
            from gello.robots.yam import YAMRobot

            robot = YAMRobot(channel="can0")
        elif args.robot == "none" or args.robot == "print":
            robot = PrintRobot(8)

        else:
            raise NotImplementedError(
                f"Robot {args.robot} not implemented; choose one of: sim_ur, "
                "sim_yam, sim_panda, sim_xarm, xarm, ur, ur_linkerhand, "
                "panda, bimanual_ur, yam, none"
            )
        try:
            server = ZMQServerRobot(robot, port=port, host=args.hostname)
            print(f"Starting robot server on port {port}")
            server.serve()
        finally:
            close_robot = getattr(robot, "close", None)
            if close_robot is not None:
                close_robot()


def main(args):
    launch_robot_server(args)


if __name__ == "__main__":
    main(tyro.cli(Args))
