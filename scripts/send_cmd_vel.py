#!/usr/bin/python3
"""向 VirtualEnv 发送机身速度命令，默认向前行驶 5 秒后停车。"""

import argparse
import math
import signal
import sys
import threading
import time
from pathlib import Path

DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "configs" / "simulator.yaml"


def finite_number(text):
    value = float(text)
    if not math.isfinite(value):
        raise argparse.ArgumentTypeError("请输入有限数值")
    return value


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG, help="仿真器 YAML 文件")
    parser.add_argument("--topic", help="覆盖配置文件中的 ros2.cmd_vel_topic")
    for name in ("vx", "vy", "vz", "wx", "wy", "wz"):
        unit = "m/s" if name.startswith("v") else "rad/s"
        parser.add_argument("--" + name, type=finite_number, default=1.0 if name == "vx" else 0.0,
                            help=f"机身 {name[-1].upper()} 轴速度，{unit}，默认 %(default)s")
    parser.add_argument("--duration", type=finite_number, default=5.0, help="持续秒数，0 表示持续到 Ctrl+C")
    parser.add_argument("--rate", type=finite_number, default=20.0, help="发布频率，默认 20 Hz")
    parser.add_argument("--wait", type=finite_number, default=5.0, help="等待订阅者的秒数，默认 5 秒")
    parser.add_argument("--stop", action="store_true", help="只发送停车命令")
    args = parser.parse_args()
    if args.duration < 0 or args.rate <= 0 or args.wait < 0:
        parser.error("duration 和 wait 不能为负，rate 必须大于零")
    if args.topic is None:
        try:
            import yaml
        except ImportError:
            parser.error("缺少 PyYAML，请使用系统 Python 并安装 python3-yaml")
        try:
            config = yaml.safe_load(args.config.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as exc:
            parser.error(f"无法读取 {args.config}，{exc}")
        if not isinstance(config, dict) or not isinstance(config.get("ros2", {}), dict):
            parser.error("配置文件的 ros2 段应为键值映射")
        args.topic = config.get("ros2", {}).get("cmd_vel_topic", "/cmd_vel")
    if not isinstance(args.topic, str) or not args.topic.strip():
        parser.error("cmd_vel 话题名称不能为空")
    return args


def main():
    args = parse_args()
    try:
        import rclpy
        from geometry_msgs.msg import Twist
        from rclpy.signals import SignalHandlerOptions
    except ImportError as exc:
        sys.exit(f"无法导入 ROS 2 Python 模块（{exc}）。请在当前终端执行 "
                 "source /opt/ros/humble/setup.bash（22.04）或 source /opt/ros/jazzy/setup.bash（24.04），"
                 "再用 /usr/bin/python3 运行本脚本。")

    # 先让发送循环退出，保持 ROS 上下文可用，直到零速度命令发送完毕。
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("virtual_env_cmd_vel")
    try:
        pub = node.create_publisher(Twist, args.topic, 1)
        print(f"等待 {pub.topic_name} 的订阅者…", flush=True)
        timeout = time.monotonic() + args.wait
        while pub.get_subscription_count() == 0:
            if time.monotonic() >= timeout:
                sys.exit("未发现订阅者。请检查仿真器是否以 --ros2 启动、话题名和 ROS_DOMAIN_ID 是否一致。")
            if stop.wait(0.05):
                return

        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.linear.z = args.vx, args.vy, args.vz
        cmd.angular.x, cmd.angular.y, cmd.angular.z = args.wx, args.wy, args.wz
        try:
            if not args.stop:
                print(f"{pub.topic_name}  线速度 ({args.vx:g}, {args.vy:g}, {args.vz:g}) m/s  "
                      f"角速度 ({args.wx:g}, {args.wy:g}, {args.wz:g}) rad/s  "
                      f"{args.rate:g} Hz，按 Ctrl+C 停车", flush=True)
                start = time.monotonic()
                end = start + args.duration if args.duration else math.inf
                next_send = start
                while not stop.is_set() and time.monotonic() < end:
                    pub.publish(cmd)
                    next_send += 1.0 / args.rate
                    now = time.monotonic()
                    if next_send < now:
                        next_send = now + 1.0 / args.rate
                    stop.wait(max(0.0, min(next_send, end) - now))
        finally:
            # 仿真器会保留最后一次命令，因此退出前重复发送零速度。
            for _ in range(5):
                pub.publish(Twist())
                time.sleep(0.03)
            print("已发送零速度命令。")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
