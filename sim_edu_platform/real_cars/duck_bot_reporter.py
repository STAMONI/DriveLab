#!/usr/bin/env python3
"""
双足机械鸭（duck_bot）双向通信工具（位姿上报 + 接收网页指令 + 实时执行反馈）

用法（在树莓派 / Jetson / 机载板运行，零第三方依赖）：

1) 在鸭子机器人主控代码中导入：
   from duck_bot_reporter import DuckBotClient

   def on_cmd(cmd):
       act = cmd["action"]  # wave_hello / interactive_patrol / go_football / standby / estop
       if act == "wave_hello":
           duck.send_feedback("running", "正在挥翅打招呼…", state="挥翅打招呼", cmd_id=cmd["cmd_id"])
           # TODO: 调用舵机/步态动作
           duck.send_feedback("done", "打招呼完成", state="待命", cmd_id=cmd["cmd_id"])

   duck = DuckBotClient("http://<SERVER_IP>:8099", on_command=on_cmd)
   duck.send_pose(x=3.5, y=1.1, yaw=0.0, v=0.2, state="交互区巡检")

2) 独立运行测试（心跳监听网页指令并自动回传反馈）：
   python3 duck_bot_reporter.py --server http://<SERVER_IP>:8099
"""

import argparse
import json
import time
import urllib.request


class DuckBotClient:
    def __init__(
        self,
        server: str = "http://127.0.0.1:8099",
        bot_id: str = "duck_bot",
        name: str = "鸭子机器人",
        on_command=None,
        rate_hz: float = 10.0,
        timeout: float = 0.5,
    ):
        self.base = server.rstrip("/")
        self.bot_id = bot_id
        self.name = name
        self.on_command = on_command
        self.min_interval = 1.0 / max(1.0, float(rate_hz))
        self.timeout = float(timeout)
        self._last_sent = 0.0

    def _post(self, path: str, payload: dict) -> dict:
        data = json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(
            self.base + path,
            data=data,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=self.timeout) as resp:
            return json.loads(resp.read().decode("utf-8", errors="replace"))

    def send_pose(self, x: float, y: float, yaw: float = 0.0, v: float = 0.0, battery=None, state: str = "在线", force: bool = False) -> list:
        now = time.time()
        if not force and (now - self._last_sent) < self.min_interval:
            return []
        self._last_sent = now
        payload = {
            "id": self.bot_id,
            "type": "duck",
            "name": self.name,
            "x": round(float(x), 4),
            "y": round(float(y), 4),
            "yaw": round(float(yaw), 4),
            "v": round(float(v), 3),
            "state": state,
            "frame": "arena_1x",
        }
        if battery is not None:
            payload["battery"] = round(float(battery), 1)
        try:
            res = self._post("/api/real_cars/pose", payload)
            cmds = res.get("pending_commands") or []
            if cmds and callable(self.on_command):
                for c in cmds:
                    self.on_command(c)
            return cmds
        except Exception:
            return []

    def send_feedback(self, status: str, message: str, state: str = "", action: str = "", cmd_id: str = "") -> bool:
        try:
            self._post("/api/real_cars/feedback", {
                "id": self.bot_id,
                "cmd_id": cmd_id,
                "action": action,
                "status": status,
                "state": state,
                "message": message,
            })
            return True
        except Exception:
            return False


def main():
    parser = argparse.ArgumentParser(description="DriveCore 鸭子机器人双向通信客户端")
    parser.add_argument("--server", default="http://127.0.0.1:8099", help="DriveCore 服务地址")
    parser.add_argument("--x", type=float, default=3.6, help="初始 X (1x m)")
    parser.add_argument("--y", type=float, default=1.1, help="初始 Y (1x m)")
    parser.add_argument("--rate", type=float, default=5.0, help="心跳频率 Hz")
    args = parser.parse_args()

    state = {"text": "交互区待命"}

    def handle_cmd(cmd):
        act = cmd.get("action", "")
        lbl = cmd.get("label", act)
        cid = cmd.get("cmd_id", "")
        print(f"[duck_bot] Received command: {act} ({lbl})")
        state["text"] = lbl
        client.send_feedback("running", f"已接收并开始执行：{lbl}", state=lbl, action=act, cmd_id=cid)
        # 在此处对接真实舵机 / 步态控制脚本
        client.send_feedback("done", f"动作执行完成：{lbl}", state="交互区待命", action=act, cmd_id=cid)
        state["text"] = "交互区待命"

    client = DuckBotClient(server=args.server, on_command=handle_cmd, rate_hz=args.rate)
    print(f"[duck_bot] Connected to {args.server}, waiting for commands...")
    try:
        while True:
            client.send_pose(args.x, args.y, 0.0, 0.0, battery=92.0, state=state["text"])
            time.sleep(1.0 / max(1.0, args.rate))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
