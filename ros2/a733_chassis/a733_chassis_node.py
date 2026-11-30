#!/usr/bin/env python3
import json
import socket
import time
from pathlib import Path
from typing import Any

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32, Int8, Int64, String, UInt8, UInt64


DEFAULT_SOCKET = Path("/run/a733-chassis.sock")


def state_from_line(line: str) -> dict[str, Any]:
    if not line.startswith("ok"):
        return {"status": "error", "error": line}
    state: dict[str, Any] = {"status": "ok"}
    for part in line.split()[1:]:
        if "=" not in part:
            continue
        key, value = part.split("=", 1)
        try:
            state[key] = float(value) if "." in value else int(value)
        except ValueError:
            state[key] = value
    return state


class ServiceClient:
    def __init__(self, socket_path: Path) -> None:
        self.socket_path = socket_path

    def request(self, command: str, timeout: float = 1.0) -> dict[str, Any]:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
            client.settimeout(timeout)
            client.connect(str(self.socket_path))
            client.sendall((command.strip() + "\n").encode("ascii"))
            return state_from_line(client.recv(4096).decode("utf-8", "replace").strip())


class A733ChassisNode(Node):
    def __init__(self) -> None:
        super().__init__("a733_chassis")
        self.declare_parameter("hz", 50.0)
        self.declare_parameter("socket_path", str(DEFAULT_SOCKET))
        self.client = ServiceClient(Path(str(self.get_parameter("socket_path").value)))
        self.count_pub = self.create_publisher(Int64, "a733/counter/count", 10)
        self.direction_pub = self.create_publisher(Int8, "a733/counter/direction", 10)
        self.invalid_pub = self.create_publisher(UInt64, "a733/counter/invalid_transitions", 10)
        self.last_state_pub = self.create_publisher(UInt8, "a733/counter/last_state", 10)
        self.service_state_pub = self.create_publisher(String, "a733/service_state", 10)
        self.create_subscription(Float32, "a733/steering", self.set_steering, 10)
        self.create_subscription(Float32, "a733/motor_pwm", self.set_motor_pwm, 10)
        self.create_subscription(Float32, "a733/target_encoder_rate", self.set_target_encoder_rate, 10)
        period = 1.0 / float(self.get_parameter("hz").value)
        self.create_timer(period, self.tick)
        self._last_log = 0.0

    def set_steering(self, msg: Float32) -> None:
        self.send(f"steering {float(msg.data):.6g}")

    def set_motor_pwm(self, msg: Float32) -> None:
        raw = max(-255, min(255, int(float(msg.data))))
        self.send(f"motor_pwm {raw}")

    def set_target_encoder_rate(self, msg: Float32) -> None:
        self.send(f"target_encoder_rate {float(msg.data):.6g}")

    def send(self, command: str) -> None:
        try:
            state = self.client.request(command)
            self.publish_state(state)
        except Exception as exc:
            self.get_logger().error(f"chassis service command failed: {exc}")

    def tick(self) -> None:
        try:
            state = self.client.request("state")
            self.publish_state(state)
        except Exception as exc:
            self.get_logger().error(f"chassis service state failed: {exc}")

    def publish_state(self, state: dict[str, Any]) -> None:
        self.service_state_pub.publish(String(data=json.dumps(state, separators=(",", ":"))))
        if state.get("status") != "ok":
            return
        self.count_pub.publish(Int64(data=int(state.get("count", 0))))
        self.direction_pub.publish(Int8(data=int(state.get("direction", 0))))
        self.invalid_pub.publish(UInt64(data=int(state.get("invalid_transitions", 0))))
        self.last_state_pub.publish(UInt8(data=int(state.get("last_state", 0))))
        now = time.monotonic()
        if now - self._last_log >= 1.0:
            self._last_log = now
            self.get_logger().info(
                f"count={state.get('count', 0)} direction={state.get('direction', 0)} "
                f"invalid={state.get('invalid_transitions', 0)} last_state={state.get('last_state', 0)}"
            )

    def destroy_node(self) -> bool:
        try:
            self.client.request("stop")
        except Exception:
            pass
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = A733ChassisNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
