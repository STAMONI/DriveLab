import json
import os
import shlex
import subprocess
import time
import urllib.error
import urllib.request
from base64 import b64encode
from typing import List

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import SetBool

import cv2
import numpy as np


class LlmDialogNode(Node):
    def __init__(self):
        super().__init__("llm_dialog_node")

        self.declare_parameter("kws_topic", "/speech/kws/detected")
        self.declare_parameter("asr_final_topic", "/speech/asr/final")
        self.declare_parameter("asr_service_name", "/speech/asr/enable")
        self.declare_parameter("tts_input_topic", "/speech/tts/input")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("image_topic", "/image")
        self.declare_parameter("wake_reply_reenable_delay_sec", 1.0)
        self.declare_parameter("wake_asr_ignore_sec", 1.2)
        self.declare_parameter("wake_window_sec", 10.0)
        self.declare_parameter("wake_cooldown_sec", 1.5)
        self.declare_parameter("single_turn_mode", True)
        self.declare_parameter("history_turns", 6)
        self.declare_parameter(
            "system_prompt", "你是小鱼，一个机器人语音助手，回答简短、自然、口语化。"
        )
        self.declare_parameter(
            "llm_api_url", "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions"
        )
        self.declare_parameter("llm_model", "qwen-plus")
        self.declare_parameter("vision_api_url", "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions")
        self.declare_parameter("vision_model", "qwen-vl-max-latest")
        self.declare_parameter("llm_temperature", 0.7)
        self.declare_parameter("llm_timeout_sec", 20.0)
        self.declare_parameter("vision_timeout_sec", 40.0)
        self.declare_parameter("vision_max_image_edge", 960)
        self.declare_parameter("vision_jpeg_quality", 75)
        self.declare_parameter("shell_tool_timeout_sec", 10.0)
        self.declare_parameter("max_shell_output_chars", 1200)
        self.declare_parameter("api_key", "")

        self.kws_topic = self.get_parameter("kws_topic").value
        self.asr_final_topic = self.get_parameter("asr_final_topic").value
        self.asr_service_name = self.get_parameter("asr_service_name").value
        self.tts_input_topic = self.get_parameter("tts_input_topic").value
        self.cmd_vel_topic = self.get_parameter("cmd_vel_topic").value
        self.image_topic = self.get_parameter("image_topic").value
        self.wake_reply_reenable_delay_sec = float(
            self.get_parameter("wake_reply_reenable_delay_sec").value
        )
        self.wake_asr_ignore_sec = float(self.get_parameter("wake_asr_ignore_sec").value)
        self.wake_window_sec = float(self.get_parameter("wake_window_sec").value)
        self.wake_cooldown_sec = float(self.get_parameter("wake_cooldown_sec").value)
        self.single_turn_mode = bool(self.get_parameter("single_turn_mode").value)
        self.history_turns = int(self.get_parameter("history_turns").value)
        self.system_prompt = str(self.get_parameter("system_prompt").value)
        self.llm_api_url = str(self.get_parameter("llm_api_url").value)
        self.llm_model = str(self.get_parameter("llm_model").value)
        self.vision_api_url = str(self.get_parameter("vision_api_url").value)
        self.vision_model = str(self.get_parameter("vision_model").value)
        self.llm_temperature = float(self.get_parameter("llm_temperature").value)
        self.llm_timeout_sec = float(self.get_parameter("llm_timeout_sec").value)
        self.vision_timeout_sec = float(self.get_parameter("vision_timeout_sec").value)
        self.vision_max_image_edge = int(
            self.get_parameter("vision_max_image_edge").value
        )
        self.vision_jpeg_quality = int(self.get_parameter("vision_jpeg_quality").value)
        self.shell_tool_timeout_sec = float(
            self.get_parameter("shell_tool_timeout_sec").value
        )
        self.max_shell_output_chars = int(
            self.get_parameter("max_shell_output_chars").value
        )

        key_from_param = str(self.get_parameter("api_key").value).strip()
        key_from_env = os.getenv("DASHSCOPE_API_KEY", "").strip()
        self.api_key = key_from_param or key_from_env

        self.last_wake_ts = 0.0
        self.awake_until_ts = 0.0
        self.last_wake_word = ""
        self.ignore_asr_until_ts = 0.0
        self.history: List[dict] = []
        self.busy = False
        self.cv_bridge = CvBridge()
        self.latest_image_msg = None
        self.latest_image_ts = 0.0
        self.latest_image_lock = None
        self.speed_stop_timer = None
        self.speed_publish_timer = None
        self.active_twist = Twist()

        self.tts_pub = self.create_publisher(String, self.tts_input_topic, 10)
        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.asr_toggle_client = self.create_client(SetBool, self.asr_service_name)
        self.create_subscription(String, self.kws_topic, self._on_kws, 10)
        self.create_subscription(String, self.asr_final_topic, self._on_asr_final, 10)
        self.create_subscription(Image, self.image_topic, self._on_image, 1)
        #
        self.get_logger().info("LLM dialog node started")
        if not self.api_key:
            self.get_logger().warn(
                "No API key found. Set DASHSCOPE_API_KEY env var or pass api_key parameter."
            )

    def _on_kws(self, msg: String):
        now = time.time()
        if now - self.last_wake_ts < self.wake_cooldown_sec:
            return

        self.last_wake_ts = now
        self.awake_until_ts = now + self.wake_window_sec
        self.ignore_asr_until_ts = now + self.wake_asr_ignore_sec
        wake_word = self._normalize_text(msg.data)
        self.last_wake_word = wake_word
        self.get_logger().info(
            f"Wake detected: {wake_word if wake_word else 'unknown'}"
        )
        self._set_asr_enabled(False)
        self._speak("我在")
        time.sleep(max(0.0, self.wake_reply_reenable_delay_sec))
        self._set_asr_enabled(True)

    def _on_asr_final(self, msg: String):
        text = self._normalize_text(msg.data)
        text = self._strip_wake_prefix(text)
        if not text:
            return

        now = time.time()
        if now < self.ignore_asr_until_ts:
            self.get_logger().info(f"Ignoring early ASR after wake: {text}")
            return

        if now > self.awake_until_ts:
            return

        if self.busy:
            self.get_logger().info("Still processing previous request, skipping")
            return

        self.busy = True
        try:
            self._set_asr_enabled(False)
            self.awake_until_ts = 0.0
            self.get_logger().info(f"User: {text}")
            answer = self._ask_llm(text)
            self.get_logger().info(f"Assistant: {answer}")
            self._speak(answer)
            if not self.single_turn_mode:
                self.awake_until_ts = time.time() + self.wake_window_sec
        finally:
            self.busy = False

    def _normalize_text(self, text: str) -> str:
        return "".join(text.split()).strip("，。！？!?,.、")

    def _strip_wake_prefix(self, text: str) -> str:
        if not self.last_wake_word:
            return text

        normalized = self._normalize_text(text)
        if not normalized:
            return ""

        wake_word = self.last_wake_word
        if normalized == wake_word:
            return ""
        if normalized.startswith(wake_word):
            return normalized[len(wake_word) :].lstrip("，。！？!?,.、")
        return normalized

    def _ask_llm(self, user_text: str) -> str:
        if not self.api_key:
            return "我还没有配置大模型密钥，请先配置 DASHSCOPE_API_KEY。"

        messages = [{"role": "system", "content": self.system_prompt}]
        messages.extend(self.history[-2 * self.history_turns :])
        messages.append({"role": "user", "content": user_text})

        answer = self._run_tool_call_roundtrip(messages)
        if not answer:
            answer = "我刚刚没组织好语言，可以再说一遍吗？"

        self.history.append({"role": "user", "content": user_text})
        self.history.append({"role": "assistant", "content": answer})
        self.history = self.history[-2 * self.history_turns :]
        return answer

    def _run_tool_call_roundtrip(self, messages: List[dict]) -> str:
        response_message = self._chat_completion(messages, tools=self._tool_specs())
        tool_calls = self._normalize_tool_calls(response_message.get("tool_calls", []))
        if not tool_calls:
            return str(response_message.get("content", "")).strip()

        assistant_content = response_message.get("content") or ""
        messages.append(
            {
                "role": "assistant",
                "content": assistant_content,
                "tool_calls": tool_calls,
            }
        )

        for tool_call in tool_calls:
            tool_name = tool_call.get("function", {}).get("name", "")
            raw_arguments = tool_call.get("function", {}).get("arguments", "{}")
            try:
                arguments = json.loads(raw_arguments) if raw_arguments else {}
            except json.JSONDecodeError:
                arguments = {}
            result = self._execute_tool(tool_name, arguments)
            messages.append(
                {
                    "role": "tool",
                    "tool_call_id": tool_call.get("id", tool_name),
                    "name": tool_name,
                    "content": json.dumps(result, ensure_ascii=False),
                }
            )

        final_message = self._chat_completion(messages)
        return str(final_message.get("content", "")).strip()

    def _normalize_tool_calls(self, tool_calls) -> List[dict]:
        normalized = []
        if not isinstance(tool_calls, list):
            return normalized

        for index, tool_call in enumerate(tool_calls):
            if not isinstance(tool_call, dict):
                continue

            function = tool_call.get("function")
            if not isinstance(function, dict):
                continue

            name = str(function.get("name", "")).strip()
            if not name:
                self.get_logger().warn(f"Skipping invalid tool call without name: {tool_call}")
                continue

            arguments = function.get("arguments", "{}")
            if isinstance(arguments, dict):
                arguments = json.dumps(arguments, ensure_ascii=False)
            elif not isinstance(arguments, str):
                arguments = "{}"

            normalized.append(
                {
                    "id": str(tool_call.get("id", f"tool_call_{index}")),
                    "type": "function",
                    "function": {
                        "name": name,
                        "arguments": arguments,
                    },
                }
            )

        return normalized

    def _chat_completion(self, messages: List[dict], tools=None) -> dict:
        payload = {
            "model": self.llm_model,
            "messages": messages,
            "temperature": self.llm_temperature,
        }
        if tools:
            payload["tools"] = tools
            payload["tool_choice"] = "auto"

        req = urllib.request.Request(
            self.llm_api_url,
            data=json.dumps(payload).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "Authorization": f"Bearer {self.api_key}",
            },
            method="POST",
        )

        try:
            with urllib.request.urlopen(req, timeout=self.llm_timeout_sec) as resp:
                raw = resp.read().decode("utf-8")
            data = json.loads(raw)
            return data.get("choices", [{}])[0].get("message", {})
        except urllib.error.HTTPError as e:
            try:
                detail = e.read().decode("utf-8", errors="ignore")
            except:
                detail = f"HTTP {e.code}: {e.reason}"
            self.get_logger().error(f"LLM HTTP error ({e.code}): {detail}")
            return {"content": "请求大模型失败了，请稍后再试。"}
        except Exception as e:
            self.get_logger().error(f"LLM call failed: {e}")
            return {"content": "我这边网络有点忙，请稍后再试。"}

    def _tool_specs(self) -> List[dict]:
        return [
            {
                "type": "function",
                "function": {
                    "name": "run_shell_command",
                    "description": "在机器人主机上执行一条 shell 命令并返回输出。适合启动程序、查看状态、执行终端操作。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "command": {
                                "type": "string",
                                "description": "要执行的完整 shell 命令",
                            }
                        },
                        "required": ["command"],
                    },
                },
            },
            {
                "type": "function",
                "function": {
                    "name": "control_robot_speed",
                    "description": "控制机器人速度。可以前进、后退、左转、右转、停止。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "linear_x": {"type": "number"},
                            "linear_y": {"type": "number"},
                            "angular_z": {"type": "number"},
                            "duration_sec": {
                                "type": "number",
                                "description": "保持该速度的秒数，0 表示立即发布一次",
                            },
                        },
                        "required": ["linear_x", "angular_z"],
                    },
                },
            },
            {
                "type": "function",
                "function": {
                    "name": "analyze_camera_image",
                    "description": "获取最新一帧相机图像并分析其内容，例如查看桌面、门口、屏幕或障碍物。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "question": {
                                "type": "string",
                                "description": "希望模型回答的图像问题",
                            }
                        },
                        "required": ["question"],
                    },
                },
            },
        ]

    def _execute_tool(self, tool_name: str, arguments: dict) -> dict:
        self.get_logger().info(f"Tool call: {tool_name} args={arguments}")
        if tool_name == "run_shell_command":
            return self._tool_run_shell_command(arguments)
        if tool_name == "control_robot_speed":
            return self._tool_control_robot_speed(arguments)
        if tool_name == "analyze_camera_image":
            return self._tool_analyze_camera_image(arguments)
        return {"ok": False, "error": f"unknown tool: {tool_name}"}

    def _tool_run_shell_command(self, arguments: dict) -> dict:
        command = str(arguments.get("command", "")).strip()
        if not command:
            return {"ok": False, "error": "command is empty"}
        try:
            proc = subprocess.run(
                ["bash", "-lc", command],
                capture_output=True,
                text=True,
                timeout=self.shell_tool_timeout_sec,
            )
        except subprocess.TimeoutExpired:
            return {
                "ok": False,
                "error": f"command timed out after {self.shell_tool_timeout_sec:.1f}s",
            }
        output = (proc.stdout or "") + (proc.stderr or "")
        output = output.strip()
        if len(output) > self.max_shell_output_chars:
            output = output[: self.max_shell_output_chars] + "..."
        return {
            "ok": proc.returncode == 0,
            "returncode": proc.returncode,
            "output": output,
            "command": command,
        }

    def _tool_control_robot_speed(self, arguments: dict) -> dict:
        linear_x = float(arguments.get("linear_x", 0.0))
        linear_y = float(arguments.get("linear_y", 0.0))
        angular_z = float(arguments.get("angular_z", 0.0))
        duration_sec = max(0.0, float(arguments.get("duration_sec", 0.0)))

        msg = Twist()
        msg.linear.x = linear_x
        msg.linear.y = linear_y
        msg.angular.z = angular_z
        self.active_twist = msg

        if self.speed_publish_timer is not None:
            self.speed_publish_timer.cancel()
            self.speed_publish_timer = None
        if self.speed_stop_timer is not None:
            self.speed_stop_timer.cancel()
            self.speed_stop_timer = None

        self.cmd_vel_pub.publish(self.active_twist)
        self.speed_publish_timer = self.create_timer(0.1, self._publish_active_twist)

        if duration_sec > 0.0:
            self.speed_stop_timer = self.create_timer(duration_sec, self._stop_robot_once)

        return {
            "ok": True,
            "linear_x": linear_x,
            "linear_y": linear_y,
            "angular_z": angular_z,
            "duration_sec": duration_sec,
        }

    def _stop_robot_once(self):
        self.active_twist = Twist()
        self.cmd_vel_pub.publish(self.active_twist)
        if self.speed_publish_timer is not None:
            self.speed_publish_timer.cancel()
            self.speed_publish_timer = None
        if self.speed_stop_timer is not None:
            self.speed_stop_timer.cancel()
            self.speed_stop_timer = None

    def _publish_active_twist(self):
        self.cmd_vel_pub.publish(self.active_twist)

    def _tool_analyze_camera_image(self, arguments: dict) -> dict:
        question = str(arguments.get("question", "")).strip()
        if not question:
            return {"ok": False, "error": "question is empty"}
        if self.latest_image_msg is None:
            return {"ok": False, "error": "no image received on camera topic yet"}
        if not self.api_key:
            return {"ok": False, "error": "DASHSCOPE_API_KEY is not configured"}

        try:
            cv_image = self.cv_bridge.imgmsg_to_cv2(self.latest_image_msg, desired_encoding="bgr8")
            height, width = cv_image.shape[:2]
            max_edge = max(height, width)
            if self.vision_max_image_edge > 0 and max_edge > self.vision_max_image_edge:
                scale = self.vision_max_image_edge / float(max_edge)
                cv_image = cv2.resize(
                    cv_image,
                    (int(width * scale), int(height * scale)),
                    interpolation=cv2.INTER_AREA,
                )

            ok, encoded = cv2.imencode(
                ".jpg",
                cv_image,
                [int(cv2.IMWRITE_JPEG_QUALITY), self.vision_jpeg_quality],
            )
            if not ok:
                return {"ok": False, "error": "failed to encode image as JPEG"}
            self.get_logger().info(
                f"Vision request image size: {cv_image.shape[1]}x{cv_image.shape[0]}, jpeg={len(encoded.tobytes())} bytes"
            )
            image_b64 = b64encode(encoded.tobytes()).decode("ascii")
            payload = {
                "model": self.vision_model,
                "messages": [
                    {
                        "role": "user",
                        "content": [
                            {"type": "text", "text": question},
                            {
                                "type": "image_url",
                                "image_url": {
                                    "url": f"data:image/jpeg;base64,{image_b64}"
                                },
                            },
                        ],
                    }
                ],
            }
            req = urllib.request.Request(
                self.vision_api_url,
                data=json.dumps(payload).encode("utf-8"),
                headers={
                    "Content-Type": "application/json",
                    "Authorization": f"Bearer {self.api_key}",
                },
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=self.vision_timeout_sec) as resp:
                raw = resp.read().decode("utf-8")
            data = json.loads(raw)
            answer = (
                data.get("choices", [{}])[0]
                .get("message", {})
                .get("content", "")
                .strip()
            )
            return {"ok": True, "answer": answer}
        except urllib.error.HTTPError as exc:
            try:
                detail = exc.read().decode("utf-8", errors="ignore")
            except Exception:
                detail = str(exc)
            if exc.code == 403:
                return {
                    "ok": False,
                    "error": "当前 DashScope 账号对视觉模型没有访问权限（HTTP 403 access_denied）",
                    "detail": detail,
                }
            return {
                "ok": False,
                "error": f"vision api http error: {exc.code}",
                "detail": detail,
            }
        except TimeoutError:
            return {
                "ok": False,
                "error": f"camera analysis timed out after {self.vision_timeout_sec:.1f}s",
            }
        except Exception as exc:
            return {"ok": False, "error": str(exc)}

    def _on_image(self, msg: Image):
        self.latest_image_msg = msg

    def _speak(self, text: str):
        msg = String()
        msg.data = text
        self.tts_pub.publish(msg)

    def _set_asr_enabled(self, enabled: bool):
        if not self.asr_toggle_client.wait_for_service(timeout_sec=0.2):
            self.get_logger().warn(
                f"ASR toggle service unavailable: {self.asr_service_name}"
            )
            return

        request = SetBool.Request()
        request.data = enabled
        future = self.asr_toggle_client.call_async(request)

        def _done_callback(done_future):
            try:
                response = done_future.result()
                if response is None or not response.success:
                    self.get_logger().warn(
                        f"ASR toggle failed: enabled={enabled}, response={response}"
                    )
            except Exception as exc:
                self.get_logger().warn(f"ASR toggle call failed: {exc}")

        future.add_done_callback(_done_callback)


def main(args=None):
    rclpy.init(args=args)
    node = LlmDialogNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
