import threading
from pathlib import Path

import numpy as np
from std_srvs.srv import SetBool


PCM_MAX = 32768.0
PCM_MIN = -32768
PCM_MAX_INT16 = 32767


def ensure_file(path: str) -> str:
    if not Path(path).is_file():
        raise FileNotFoundError(path)
    return path


def string_param(node, name: str) -> str:
    return str(node.get_parameter(name).value)


def int_param(node, name: str) -> int:
    return int(node.get_parameter(name).value)


def float_param(node, name: str) -> float:
    return float(node.get_parameter(name).value)


def bool_param(node, name: str) -> bool:
    return bool(node.get_parameter(name).value)


def audio_frame_to_float32(msg) -> np.ndarray:
    if msg.encoding != "S16_LE":
        raise ValueError(f"Unsupported encoding: {msg.encoding}")
    return np.frombuffer(bytes(msg.data), dtype=np.int16).astype(np.float32) / PCM_MAX


def float32_to_pcm16_bytes(samples: np.ndarray) -> bytes:
    clipped = np.clip(samples, -1.0, 1.0)
    pcm = np.round(clipped * PCM_MAX).astype(np.int32)
    pcm = np.clip(pcm, PCM_MIN, PCM_MAX_INT16).astype(np.int16)
    return pcm.tobytes()


class ToggleMixin:
    def __init__(self):
        self.enabled = True
        self._enabled_lock = threading.Lock()

    def create_toggle_service(self, node, service_name: str):
        node.create_service(SetBool, service_name, self._handle_toggle)

    def is_enabled(self) -> bool:
        with self._enabled_lock:
            return self.enabled

    def _handle_toggle(self, request, response):
        with self._enabled_lock:
            self.enabled = bool(request.data)
        response.success = True
        response.message = f"enabled={self.enabled}"
        return response
