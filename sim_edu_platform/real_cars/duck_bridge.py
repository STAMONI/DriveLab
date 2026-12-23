#!/usr/bin/env python3
"""
Microduck-Console-Studio-V260 (R17) Direct Bridge for DriveCore (:8099).

Zero external dependencies (Python stdlib only). Speaks the exact protocol of
`Microduck-Console-Studio-V260/console.py`, `controls.py`, and `control_socket.py`:
  - GET  /api/config          -> fetches control_token & version
  - GET  /api/snapshot        -> polls 15-servo status, max temp, IMU roll/pitch, bus mode, volume, skills
  - POST /api/control         -> one-shot actions (`catalog`, `action` -> `robot.do`, `set_volume`, `connect`)
  - WS   /api/control/socket  -> persistent `r17-control` WebSocket for virtual gamepad (`webpad_state` / `webpad_close`)
"""

import base64
import hashlib
import json
import os
import secrets
import socket
import struct
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
WS_PROTOCOL = "r17-control"

DEFAULT_SKILLS = [
    {"key": "sit_toggle", "label": "坐下 / 站起"},
    {"key": "ground_pick", "label": "低头捡物"},
    {"key": "kick_left", "label": "左脚踢球"},
    {"key": "kick_right", "label": "右脚踢球"},
    {"key": "roulade", "label": "前滚翻"},
    {"key": "play_dead", "label": "装死"},
]


def _empty_axes() -> dict:
    return {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0, "lt": 0.0, "rt": 0.0, "dx": 0.0, "dy": 0.0}


def _ws_pack_client_frame(opcode: int, payload: bytes) -> bytes:
    """RFC 6455 masked client frame."""
    mask = os.urandom(4)
    length = len(payload)
    if length < 126:
        header = bytes([0x80 | (opcode & 0x0F), 0x80 | length])
    elif length < 65536:
        header = bytes([0x80 | (opcode & 0x0F), 0x80 | 126]) + struct.pack("!H", length)
    else:
        header = bytes([0x80 | (opcode & 0x0F), 0x80 | 127]) + struct.pack("!Q", length)
    masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
    return header + mask + masked


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise EOFError("WebSocket closed")
        buf.extend(chunk)
    return bytes(buf)


def _ws_read_server_frame(sock: socket.socket):
    """Read one unmasked server frame."""
    a, b = _recv_exact(sock, 2)
    opcode = a & 0x0F
    length = b & 0x7F
    if length == 126:
        length = struct.unpack("!H", _recv_exact(sock, 2))[0]
    elif length == 127:
        length = struct.unpack("!Q", _recv_exact(sock, 8))[0]
    payload = _recv_exact(sock, length) if length else b""
    return opcode, payload


class _R17ControlWS:
    """Minimal synchronous RFC 6455 client for Microduck `/api/control/socket`."""

    def __init__(self, base_url: str, token: str):
        self.base_url = base_url.rstrip("/")
        self.token = token
        self.sock = None
        self.lock = threading.Lock()
        self.msg_id = 0

    def connect(self, timeout: float = 2.0):
        parsed = urllib.parse.urlparse(self.base_url)
        host = parsed.hostname or "127.0.0.1"
        port = parsed.port or (443 if parsed.scheme == "https" else 80)
        netloc = f"{host}:{port}" if parsed.port else host

        key = base64.b64encode(os.urandom(16)).decode("ascii")
        expected_accept = base64.b64encode(
            hashlib.sha1((key + WS_GUID).encode("ascii")).digest()
        ).decode("ascii")

        sock = socket.create_connection((host, port), timeout=timeout)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        req = (
            f"GET /api/control/socket HTTP/1.1\r\n"
            f"Host: {netloc}\r\n"
            f"Origin: http://{netloc}\r\n"
            f"Upgrade: websocket\r\n"
            f"Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            f"Sec-WebSocket-Version: 13\r\n"
            f"Sec-WebSocket-Protocol: {WS_PROTOCOL}, r17-auth.{self.token}\r\n"
            f"\r\n"
        )
        sock.sendall(req.encode("ascii"))

        raw = bytearray()
        while b"\r\n\r\n" not in raw:
            chunk = sock.recv(4096)
            if not chunk:
                sock.close()
                raise ConnectionError("Microduck WS handshake closed")
            raw.extend(chunk)
            if len(raw) > 16384:
                sock.close()
                raise ConnectionError("Microduck WS handshake too large")

        head_text = raw.split(b"\r\n\r\n", 1)[0].decode("latin1")
        lines = head_text.split("\r\n")
        if not lines or "101" not in lines[0]:
            sock.close()
            raise ConnectionError(f"Microduck WS rejected: {lines[0] if lines else 'empty'}")
        hdrs = {}
        for ln in lines[1:]:
            if ":" in ln:
                k, v = ln.split(":", 1)
                hdrs[k.strip().lower()] = v.strip()
        if hdrs.get("sec-websocket-accept") != expected_accept:
            sock.close()
            raise ConnectionError("Microduck WS bad Sec-WebSocket-Accept")

        sock.settimeout(1.5)
        self.sock = sock

    def request(self, payload: dict) -> dict:
        with self.lock:
            if self.sock is None:
                self.connect()
            self.msg_id += 1
            mid = self.msg_id
            wire = json.dumps({"id": mid, "payload": payload}, ensure_ascii=False).encode("utf-8")
            try:
                self.sock.sendall(_ws_pack_client_frame(1, wire))
                deadline = time.monotonic() + 1.6
                while time.monotonic() < deadline:
                    opcode, data = _ws_read_server_frame(self.sock)
                    if opcode == 8:
                        self.close()
                        raise ConnectionError("Microduck WS closed by server")
                    if opcode == 9:
                        self.sock.sendall(_ws_pack_client_frame(10, data))
                        continue
                    if opcode == 1:
                        row = json.loads(data.decode("utf-8", errors="replace"))
                        if row.get("event") == "input-status":
                            continue
                        if row.get("id") == mid:
                            if row.get("error"):
                                raise RuntimeError(str(row["error"]))
                            return row.get("result") or {}
                raise TimeoutError("Microduck WS reply timeout")
            except Exception:
                self.close()
                raise

    def close(self):
        sock, self.sock = self.sock, None
        if sock is not None:
            try:
                sock.sendall(_ws_pack_client_frame(8, b""))
            except Exception:
                pass
            try:
                sock.close()
            except Exception:
                pass


class DuckBridge:
    """Manages polling & bidirectional control to Microduck-Console-Studio-V260."""

    def __init__(self, on_telemetry, on_feedback):
        self._on_telemetry = on_telemetry
        self._on_feedback = on_feedback
        self.lock = threading.RLock()
        self._stop = threading.Event()
        self._thread = None
        self._ws = None
        self._client_id = "drivecore_" + secrets.token_hex(8)
        self._seq_input = 0
        self._seq_action = 0
        self._seq_volume = 0
        self._seq_catalog = 0
        self._token = ""
        self.cfg = {
            "enabled": False,
            "url": "http://127.0.0.1:8090",
            "camera_host": "duck-10e4.local",
            "camera_port": 8443,
            "connected": False,
            "control_connected": False,
            "real_gamepad": False,
            "mode": "",
            "phase": "",
            "homed": False,
            "policy_enabled": False,
            "volume": None,
            "volts": None,
            "max_temp_c": None,
            "servos_ok": 0,
            "servos_total": 15,
            "imu_roll": None,
            "imu_pitch": None,
            "tof_near_mm": None,
            "odom_valid": False,
            "skills": [s["key"] for s in DEFAULT_SKILLS],
            "expressions": [],
            "ai_running": False,
            "ai_ready": False,
            "ai_last_user": "",
            "ai_last_assistant": "",
            "ai_error": "",
            "last_error": "",
            "last_ok_ts": 0.0,
        }
        self._last_snapshot = None
        # Local manual gamepad state (used for demo simulation / dead-reckoning)
        self.pad_lock = threading.Lock()
        self.pad_state = {
            "axes": _empty_axes(),
            "buttons": [],
            "updated_at": 0.0,
            "active": False,
        }

    def status(self) -> dict:
        with self.lock:
            return dict(self.cfg)

    def _netloc(self, url: str) -> str:
        parsed = urllib.parse.urlparse(url)
        host = parsed.hostname or "127.0.0.1"
        return f"{host}:{parsed.port}" if parsed.port else host

    def _http_get_json(self, url: str, path: str, timeout: float = 1.2) -> dict:
        netloc = self._netloc(url)
        req = urllib.request.Request(
            url.rstrip("/") + path,
            headers={"Host": netloc, "Origin": f"http://{netloc}"},
            method="GET",
        )
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return json.loads(resp.read().decode("utf-8", errors="replace"))

    def _http_post_json(self, path: str, payload: dict, timeout: float = 2.5) -> dict:
        with self.lock:
            url = self.cfg["url"]
            token = self._token
        if not token:
            cfg = self._http_get_json(url, "/api/config", timeout=1.2)
            token = str(cfg.get("control_token") or "")
            with self.lock:
                self._token = token
        if not token:
            raise RuntimeError("未获取到 Microduck control_token")
        netloc = self._netloc(url)
        req = urllib.request.Request(
            url.rstrip("/") + path,
            data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "Host": netloc,
                "Origin": f"http://{netloc}",
                "X-Control-Token": token,
            },
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                return json.loads(resp.read().decode("utf-8", errors="replace"))
        except urllib.error.HTTPError as exc:
            try:
                body = json.loads(exc.read().decode("utf-8", errors="replace"))
                msg = body.get("error") or str(exc)
            except Exception:
                msg = str(exc)
            raise RuntimeError(msg) from exc

    def _http_post_control(self, payload: dict, timeout: float = 2.5) -> dict:
        return self._http_post_json("/api/control", payload, timeout=timeout)

    def configure(self, body: dict) -> dict:
        with self.lock:
            if "url" in body and str(body["url"]).strip():
                u = str(body["url"]).strip()
                if not u.startswith(("http://", "https://")):
                    u = "http://" + u
                if u.rstrip("/") != self.cfg["url"]:
                    self._token = ""
                    if self._ws:
                        self._ws.close()
                        self._ws = None
                self.cfg["url"] = u.rstrip("/")
            enable = bool(body.get("enabled", self.cfg["enabled"]))
            self.cfg["enabled"] = enable
            running = bool(self._thread and self._thread.is_alive() and not self._stop.is_set())
            if enable and not running:
                self._stop.clear()
                self._thread = threading.Thread(target=self._poll_worker, args=(self._stop,), daemon=True)
                self._thread.start()
            elif not enable:
                self._stop.set()
                if self._ws:
                    self._ws.close()
                    self._ws = None
                self._token = ""
                self.cfg["connected"] = False
                self.cfg["control_connected"] = False
                self.cfg["last_error"] = ""
            return dict(self.cfg)

    def _poll_worker(self, stop_evt: threading.Event):
        catalog_fetched = False
        tick = 0
        while not stop_evt.is_set():
            tick += 1
            with self.lock:
                url = self.cfg["url"]
                token = self._token
            try:
                if not token:
                    cfg_resp = self._http_get_json(url, "/api/config", timeout=1.2)
                    token = str(cfg_resp.get("control_token") or "")
                    with self.lock:
                        self._token = token
                        if cfg_resp.get("camera_host"):
                            self.cfg["camera_host"] = str(cfg_resp["camera_host"])
                        if isinstance(cfg_resp.get("camera_port"), int):
                            self.cfg["camera_port"] = int(cfg_resp["camera_port"])
                snap = self._http_get_json(url, "/api/snapshot", timeout=1.2)
                bus = snap.get("bus") or {}
                ctrl = snap.get("control") or {}
                webpad = ctrl.get("webpad") or {}
                imu = snap.get("imu") or {}
                servos = snap.get("servos") or []
                caps = snap.get("capabilities") or {}
                health = snap.get("health") or {}
                state_obj = snap.get("state") or {}
                tof = snap.get("tof") or {}

                temps = [s.get("temperature_c") for s in servos if isinstance(s.get("temperature_c"), (int, float))]
                h_max_c = (health.get("motors") or {}).get("max_c")
                if temps:
                    max_temp = round(max(temps), 1)
                elif isinstance(h_max_c, (int, float)):
                    max_temp = round(float(h_max_c), 1)
                else:
                    max_temp = None

                raw_volts = (health.get("battery") or {}).get("volts")
                if not isinstance(raw_volts, (int, float)):
                    sv_volts = [s.get("voltage_v") for s in servos if isinstance(s.get("voltage_v"), (int, float))]
                    raw_volts = (sum(sv_volts) / len(sv_volts)) if sv_volts else None
                volts = round(float(raw_volts), 2) if isinstance(raw_volts, (int, float)) else None

                # ToF 8x8 nearest valid distance (mm)
                dists = tof.get("distance_mm")
                tof_near = None
                if isinstance(dists, list):
                    valid_d = [int(d) for d in dists if isinstance(d, (int, float)) and 20 <= d <= 4000]
                    if valid_d:
                        tof_near = min(valid_d)

                # Contact odometry (state.odom.position = [x, y, z], state.odom.yaw)
                odom = state_obj.get("odom") if isinstance(state_obj.get("odom"), dict) else {}
                odom_pos = odom.get("position")
                odom_valid = (
                    isinstance(odom_pos, list) and len(odom_pos) >= 2
                    and isinstance(odom_pos[0], (int, float))
                    and isinstance(odom_pos[1], (int, float))
                )
                odom_x = float(odom_pos[0]) if odom_valid else None
                odom_y = float(odom_pos[1]) if odom_valid else None
                odom_yaw = float(odom.get("yaw", 0.0)) if odom_valid and isinstance(odom.get("yaw"), (int, float)) else 0.0

                live_servos = sum(1 for s in servos if s.get("status") == "live")
                vol = (ctrl.get("audio") or {}).get("volume")
                mode = str(bus.get("mode") or "")
                phase = str(bus.get("phase") or "")
                homed = bool(bus.get("homed"))
                policy_on = bool(bus.get("policy_enabled"))
                ctrl_conn = bool(ctrl.get("connected"))
                real_pad = bool(webpad.get("real_connected"))

                if real_pad:
                    state_txt = "实体手柄接管"
                elif policy_on:
                    state_txt = "策略行走中" if mode == "motion" else f"{mode} 运行中"
                elif homed:
                    state_txt = "HOME 待命"
                elif ctrl_conn:
                    state_txt = "已直连 · 未回位"
                else:
                    state_txt = "中控已连接"

                skills = list(caps.get("skills") or [])
                if caps.get("sitstand") and "sit_toggle" not in skills:
                    skills.insert(0, "sit_toggle")
                if caps.get("ground_pick") and "ground_pick" not in skills:
                    skills.append("ground_pick")

                ai_updates = {}
                if tick % 4 == 1:
                    try:
                        ai_st = self._http_get_json(url, "/api/ai/status", timeout=0.8)
                        ai_updates = {
                            "ai_running": bool(ai_st.get("running")),
                            "ai_ready": bool(ai_st.get("provider_ready")),
                            "ai_last_user": str(ai_st.get("last_user_text") or "")[:80],
                            "ai_last_assistant": str(ai_st.get("last_assistant_text") or "")[:80],
                            "ai_error": str(ai_st.get("error") or "")[:80],
                        }
                    except Exception:
                        pass

                with self.lock:
                    self._last_snapshot = snap
                    self.cfg.update({
                        "connected": True,
                        "control_connected": ctrl_conn,
                        "real_gamepad": real_pad,
                        "mode": mode,
                        "phase": phase,
                        "homed": homed,
                        "policy_enabled": policy_on,
                        "volume": vol if isinstance(vol, (int, float)) else self.cfg["volume"],
                        "volts": volts,
                        "max_temp_c": max_temp,
                        "servos_ok": live_servos,
                        "servos_total": len(servos) or 15,
                        "imu_roll": round(float(imu["roll_deg"]), 1) if isinstance(imu.get("roll_deg"), (int, float)) else None,
                        "imu_pitch": round(float(imu["pitch_deg"]), 1) if isinstance(imu.get("pitch_deg"), (int, float)) else None,
                        "tof_near_mm": tof_near,
                        "odom_valid": odom_valid,
                        "skills": skills or self.cfg["skills"],
                        "last_error": "",
                        "last_ok_ts": time.time(),
                        **ai_updates,
                    })

                self._on_telemetry({
                    "state": state_txt,
                    "volts": volts,
                    "max_temp_c": max_temp,
                    "servos_ok": live_servos,
                    "servos_total": len(servos) or 15,
                    "policy_enabled": policy_on,
                    "odom_valid": odom_valid,
                    "odom_x": odom_x,
                    "odom_y": odom_y,
                    "odom_yaw": odom_yaw,
                })

                if not catalog_fetched and token and ctrl_conn:
                    try:
                        with self.lock:
                            self._seq_catalog += 1
                            seq = self._seq_catalog
                        cat_res = self._http_post_control(
                            {"action": "catalog", "client": self._client_id, "seq": seq},
                            timeout=1.5,
                        )
                        cat = cat_res.get("catalog") or {}
                        exps = [
                            {"key": r.get("skill") or ("emotion_" + r["name"]), "label": r.get("label") or r["name"]}
                            for r in (cat.get("expressions") or [])
                            if isinstance(r, dict) and r.get("name")
                        ]
                        with self.lock:
                            if exps:
                                self.cfg["expressions"] = exps
                        catalog_fetched = True
                    except Exception:
                        pass
            except Exception as exc:
                with self.lock:
                    self.cfg["connected"] = False
                    self.cfg["control_connected"] = False
                    self.cfg["last_error"] = str(exc)[:100]
                catalog_fetched = False
            stop_evt.wait(0.25)

    def send_gamepad(self, axes: dict, buttons: list, release: bool = False) -> dict:
        clean_axes = _empty_axes()
        if isinstance(axes, dict):
            for k in clean_axes:
                try:
                    v = float(axes.get(k, 0.0))
                    clean_axes[k] = max(-1.0, min(1.0, round(v, 3)))
                except (TypeError, ValueError):
                    pass
        clean_btns = [str(b)[:16] for b in (buttons or []) if isinstance(b, str)][:8]
        active = (not release) and (bool(clean_btns) or any(abs(v) > 0.02 for v in clean_axes.values()))

        with self.pad_lock:
            self.pad_state = {
                "axes": clean_axes if not release else _empty_axes(),
                "buttons": clean_btns if not release else [],
                "updated_at": time.time(),
                "active": active,
            }

        with self.lock:
            enabled = self.cfg["enabled"]
            url = self.cfg["url"]
            token = self._token

        if not enabled:
            return {"ok": True, "forwarded": False, "mode": "sim", "active": active}

        if not token:
            try:
                cfg_resp = self._http_get_json(url, "/api/config", timeout=1.0)
                token = str(cfg_resp.get("control_token") or "")
                with self.lock:
                    self._token = token
            except Exception as exc:
                return {"ok": False, "forwarded": False, "error": f"鸭子中控未就绪: {exc}"}

        try:
            with self.lock:
                self._seq_input += 1
                seq = self._seq_input
                if self._ws is None or self._ws.base_url != url or self._ws.token != token:
                    if self._ws:
                        self._ws.close()
                    self._ws = _R17ControlWS(url, token)
                ws = self._ws

            if release:
                payload = {"action": "webpad_close", "client": self._client_id, "seq": seq}
            else:
                payload = {
                    "action": "webpad_state",
                    "client": self._client_id,
                    "seq": seq,
                    "frame": {"axes": clean_axes, "buttons": clean_btns},
                }
            res = ws.request(payload)
            return {"ok": True, "forwarded": True, "mode": "live", "result": res}
        except Exception as exc:
            return {"ok": False, "forwarded": False, "error": str(exc)[:140]}

    def send_skill(self, skill_key: str, label: str = "", cmd_id: str = "") -> dict:
        with self.lock:
            enabled = self.cfg["enabled"]
        if not enabled:
            return {"ok": True, "forwarded": False, "mode": "sim"}
        try:
            with self.lock:
                self._seq_action += 1
                seq = self._seq_action
            res = self._http_post_control({
                "action": "action",
                "client": self._client_id,
                "seq": seq,
                "intent": {"method": "robot.do", "params": {"skill": skill_key}},
            })
            self._on_feedback({
                "id": "duck_bot",
                "cmd_id": cmd_id,
                "action": skill_key,
                "status": "done",
                "state": label or skill_key,
                "message": f"机械鸭已接受动作：{label or skill_key}",
            })
            return {"ok": True, "forwarded": True, "result": res}
        except Exception as exc:
            self._on_feedback({
                "id": "duck_bot",
                "cmd_id": cmd_id,
                "action": skill_key,
                "status": "error",
                "message": f"机械鸭动作失败：{exc}",
            })
            return {"ok": False, "forwarded": False, "error": str(exc)}

    def set_volume(self, volume: int) -> dict:
        vol = max(0, min(100, int(volume)))
        with self.lock:
            enabled = self.cfg["enabled"]
            self.cfg["volume"] = vol
        if not enabled:
            self._on_feedback({
                "id": "duck_bot", "action": "set_volume", "status": "done",
                "message": f"演示模式：机械鸭音量设为 {vol}%",
            })
            return {"ok": True, "forwarded": False, "volume": vol}
        try:
            with self.lock:
                self._seq_volume += 1
                seq = self._seq_volume
            res = self._http_post_control({
                "action": "set_volume",
                "client": self._client_id,
                "seq": seq,
                "volume": vol,
            })
            self._on_feedback({
                "id": "duck_bot", "action": "set_volume", "status": "done",
                "message": f"机械鸭音量已设为 {vol}%",
            })
            return {"ok": True, "forwarded": True, "volume": vol, "result": res}
        except Exception as exc:
            self._on_feedback({
                "id": "duck_bot", "action": "set_volume", "status": "error",
                "message": f"设置音量失败：{exc}",
            })
            return {"ok": False, "forwarded": False, "error": str(exc)}

    def send_intent(self, method: str, params: dict = None, label: str = "") -> dict:
        """Generic one-shot R17 intent (robot.init, robot.enable, robot.move, robot.do)."""
        params = params if isinstance(params, dict) else {}
        with self.lock:
            enabled = self.cfg["enabled"]
        if not enabled:
            msg = label or method
            if method == "robot.init":
                msg = "演示模式：机械鸭已回 HOME 站姿"
            elif method == "robot.enable":
                msg = "演示模式：已切换运动保持状态"
            elif method == "robot.move":
                vx = float(params.get("vx", 0.0))
                vy = float(params.get("vy", 0.0))
                vyaw = float(params.get("vyaw", 0.0))
                with self.pad_lock:
                    moving = abs(vx) > 0.01 or abs(vy) > 0.01 or abs(vyaw) > 0.01
                    self.pad_state = {
                        "axes": {
                            "lx": max(-1.0, min(1.0, -vy / 0.12 if vy else 0.0)),
                            "ly": max(-1.0, min(1.0, -vx / 0.18 if vx else 0.0)),
                            "rx": max(-1.0, min(1.0, -vyaw / 0.8 if vyaw else 0.0)),
                            "ry": 0.0, "lt": 0.0, "rt": 0.0, "dx": 0.0, "dy": 0.0,
                        },
                        "buttons": [],
                        "updated_at": time.time(),
                        "active": moving,
                    }
                return {"ok": True, "forwarded": False, "mode": "sim", "accepted": True}
            elif method == "robot.do":
                sk = str(params.get("skill") or "")
                msg = f"演示模式：执行动作 {label or sk}"
            self._on_feedback({"id": "duck_bot", "action": method, "status": "done", "message": msg})
            return {"ok": True, "forwarded": False, "mode": "sim", "accepted": True}
        try:
            with self.lock:
                self._seq_action += 1
                seq = self._seq_action
            res = self._http_post_control({
                "action": "action",
                "client": self._client_id,
                "seq": seq,
                "intent": {"method": method, "params": params},
            })
            if method != "robot.move":
                self._on_feedback({
                    "id": "duck_bot", "action": method, "status": "done",
                    "message": f"机械鸭已接受：{label or method}",
                })
            return {"ok": True, "forwarded": True, "accepted": True, "result": res}
        except Exception as exc:
            if method != "robot.move":
                self._on_feedback({
                    "id": "duck_bot", "action": method, "status": "error",
                    "message": f"机械鸭指令失败：{exc}",
                })
            return {"ok": False, "forwarded": False, "error": str(exc)}

    def refresh_catalog(self) -> dict:
        with self.lock:
            enabled = self.cfg["enabled"]
        if not enabled:
            return {"ok": True, "forwarded": False, "skills": self.cfg["skills"], "expressions": self.cfg["expressions"]}
        try:
            with self.lock:
                self._seq_catalog += 1
                seq = self._seq_catalog
            cat_res = self._http_post_control({"action": "catalog", "client": self._client_id, "seq": seq}, timeout=2.0)
            cat = cat_res.get("catalog") or {}
            skills = []
            for n in cat.get("built_in") or []:
                if n not in skills:
                    skills.append(n)
            for r in cat.get("skills") or []:
                if isinstance(r, dict) and r.get("name") and r["name"] not in skills:
                    skills.append(r["name"])
            exps = [
                {"key": r.get("skill") or ("emotion_" + r["name"]), "name": r["name"], "label": r.get("label") or r["name"]}
                for r in (cat.get("expressions") or [])
                if isinstance(r, dict) and r.get("name")
            ]
            with self.lock:
                if skills:
                    self.cfg["skills"] = skills
                if exps:
                    self.cfg["expressions"] = exps
            return {"ok": True, "forwarded": True, "skills": self.cfg["skills"], "expressions": self.cfg["expressions"]}
        except Exception as exc:
            return {"ok": False, "forwarded": False, "error": str(exc)}

    def last_snapshot(self):
        with self.lock:
            return self._last_snapshot

    def set_ai(self, enable: bool) -> dict:
        with self.lock:
            enabled = self.cfg["enabled"]
        if not enabled:
            with self.lock:
                self.cfg["ai_running"] = bool(enable)
                self.cfg["ai_ready"] = bool(enable)
                if enable:
                    self.cfg["ai_last_user"] = "你好小鸭，介绍一下场地"
                    self.cfg["ai_last_assistant"] = "欢迎来到逸夫楼智能驾驶展区！"
            self._on_feedback({
                "id": "duck_bot", "action": "ai_toggle", "status": "done",
                "message": "演示模式：" + ("已开启豆包 AI 语音互动" if enable else "已关闭 AI 语音"),
            })
            return {"ok": True, "forwarded": False, "ai_running": bool(enable)}
        try:
            path = "/api/ai/start" if enable else "/api/ai/stop"
            res = self._http_post_json(path, {}, timeout=3.0)
            with self.lock:
                self.cfg["ai_running"] = bool(enable)
            self._on_feedback({
                "id": "duck_bot", "action": "ai_toggle", "status": "done",
                "message": "已启动机械鸭豆包 AI 语音" if enable else "已停止机械鸭 AI 语音",
            })
            return {"ok": True, "forwarded": True, "ai_running": bool(enable), "result": res}
        except Exception as exc:
            self._on_feedback({
                "id": "duck_bot", "action": "ai_toggle", "status": "error",
                "message": f"AI 语音切换失败：{exc}",
            })
            return {"ok": False, "forwarded": False, "error": str(exc)}
