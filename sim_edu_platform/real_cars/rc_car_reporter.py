#!/usr/bin/env python3
"""
RC 车（Jetson C63A Ackermann）实车位姿上报工具

支持两种接入方式（零第三方依赖，仅用 Python 3 标准库）：

1) 直接在 RC_Car 控制/定位代码中导入（2 行代码）：
   from rc_car_reporter import RealCarReporter
   reporter = RealCarReporter("http://<SERVER_IP>:8099", car_id="rc_car", name="RC车 (C63A)")
   reporter.send(x=2.4, y=1.8, yaw=0.0, v=0.65)

2) 独立运行 UDP 转发服务（适合 C++ / 多进程定位脚本直接发 UDP JSON）：
   python3 rc_car_reporter.py --server http://<SERVER_IP>:8099 --udp-port 19888
   # 任意语言向 127.0.0.1:19888 发送 JSON：{"x": 2.4, "y": 1.8, "yaw": 0.0, "v": 0.5}
"""

import argparse
import json
import math
import socket
import time
import urllib.request


class RealCarReporter:
    """线程安全、带节流（默认 10 Hz）的轻量级实车位姿上报器。"""

    def __init__(
        self,
        server: str = "http://127.0.0.1:8099",
        car_id: str = "rc_car",
        name: str = "RC车 (C63A)",
        car_type: str = "rc",
        rate_hz: float = 10.0,
        offset_x: float = 0.0,
        offset_y: float = 0.0,
        offset_yaw_deg: float = 0.0,
        scale: float = 1.0,
        timeout: float = 0.4,
        on_command=None,
    ):
        self.base = server.rstrip("/")
        self.endpoint = self.base + "/api/real_cars/pose"
        self.car_id = car_id
        self.name = name
        self.car_type = car_type
        self.min_interval = 1.0 / max(1.0, float(rate_hz))
        self.offset_x = float(offset_x)
        self.offset_y = float(offset_y)
        self.offset_yaw = math.radians(float(offset_yaw_deg))
        self.scale = float(scale)
        self.timeout = float(timeout)
        self.on_command = on_command
        self._last_sent = 0.0

    def send_feedback(self, status: str, message: str, state: str = "", action: str = "", cmd_id: str = "") -> bool:
        data = json.dumps({
            "id": self.car_id,
            "cmd_id": cmd_id,
            "action": action,
            "status": status,
            "state": state,
            "message": message,
        }).encode("utf-8")
        req = urllib.request.Request(
            self.base + "/api/real_cars/feedback",
            data=data,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as resp:
                resp.read()
            return True
        except Exception:
            return False

    def send(
        self,
        x: float,
        y: float,
        yaw: float = 0.0,
        v: float = 0.0,
        battery=None,
        force: bool = False,
    ) -> bool:
        now = time.time()
        if not force and (now - self._last_sent) < self.min_interval:
            return False
        self._last_sent = now

        ca, sa = math.cos(self.offset_yaw), math.sin(self.offset_yaw)
        sx, sy = float(x) * self.scale, float(y) * self.scale
        tx = ca * sx - sa * sy + self.offset_x
        ty = sa * sx + ca * sy + self.offset_y
        tyaw = float(yaw) + self.offset_yaw

        payload = {
            "id": self.car_id,
            "type": self.car_type,
            "name": self.name,
            "x": round(tx, 4),
            "y": round(ty, 4),
            "yaw": round(tyaw, 4),
            "v": round(float(v), 3),
            "frame": "arena_1x",
        }
        if battery is not None:
            payload["battery"] = round(float(battery), 1)

        data = json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(
            self.endpoint,
            data=data,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as resp:
                res = json.loads(resp.read().decode("utf-8", errors="replace"))
            cmds = res.get("pending_commands") or []
            if cmds and callable(self.on_command):
                for c in cmds:
                    self.on_command(c)
            return cmds
        except Exception:
            return []


def run_udp_relay(args):
    reporter = RealCarReporter(
        server=args.server,
        car_id=args.id,
        name=args.name,
        car_type="rc",
        rate_hz=args.rate,
        offset_x=args.offset_x,
        offset_y=args.offset_y,
        offset_yaw_deg=args.offset_yaw,
        scale=args.scale,
    )
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", args.udp_port))
    print(f"[rc_car_reporter] Listening UDP :{args.udp_port} -> {reporter.endpoint}")
    while True:
        raw, _ = sock.recvfrom(4096)
        try:
            msg = json.loads(raw.decode("utf-8"))
            reporter.send(
                x=float(msg.get("x", 0.0)),
                y=float(msg.get("y", 0.0)),
                yaw=float(msg.get("yaw", 0.0)),
                v=float(msg.get("v", msg.get("speed", 0.0))),
                battery=msg.get("battery"),
            )
        except Exception as exc:
            print(f"[rc_car_reporter] bad packet: {exc}")


def main():
    parser = argparse.ArgumentParser(description="DriveCore RC 车位姿 UDP 转发器")
    parser.add_argument("--server", default="http://127.0.0.1:8099", help="DriveCore 服务地址")
    parser.add_argument("--id", default="rc_car", help="车辆唯一 ID")
    parser.add_argument("--name", default="RC车 (C63A)", help="地图显示名称")
    parser.add_argument("--udp-port", type=int, default=19888, help="本地监听 UDP 端口")
    parser.add_argument("--rate", type=float, default=10.0, help="最大上报频率 Hz")
    parser.add_argument("--scale", type=float, default=1.0, help="坐标缩放系数")
    parser.add_argument("--offset-x", type=float, default=0.0, help="X 原点偏移 (m)")
    parser.add_argument("--offset-y", type=float, default=0.0, help="Y 原点偏移 (m)")
    parser.add_argument("--offset-yaw", type=float, default=0.0, help="航向角偏移 (deg)")
    args = parser.parse_args()
    try:
        run_udp_relay(args)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
