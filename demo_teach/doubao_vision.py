"""豆包多模态红绿灯识别 + 本地 HSV 备选 + ROS Image 转 BGR 辅助。

零额外 pip 依赖：只用 Python 标准库 + cv2/numpy（camera 链路）。不依赖
cv_bridge，也不依赖 rclpy，方便单独 `python3` 直接调。

用法：
    from doubao_vision import recognize_traffic_light, recognize_traffic_light_hsv
    state = recognize_traffic_light(bgr_image)          # 读环境变量
    state = recognize_traffic_light(bgr_image, api_key='...', model='ep-xxx')

环境变量（都可被函数参数覆盖）：
    ARK_API_KEY / OPENAI_API_KEY / FISHBOT_LLM_KEY   火山方舟视觉 API Key
    DOUBAO_BASE_URL                        默认 https://ark.cn-beijing.volces.com/api/v3
    DOUBAO_MODEL                           默认 doubao-seed-2-0-lite-260428

返回：``'RED'`` / ``'GREEN'`` / ``'YELLOW'`` / ``'UNKNOWN'``。
调用异常（网络超时、HTTP 错误、没有 key、返回乱码）统一返回 ``'UNKNOWN'``，
错误信息写进日志，避免把识别失败误当成绿灯。
"""

import base64
import json
import logging
import os
import re
import urllib.error
import urllib.request

import cv2
import numpy as np

__all__ = [
    'recognize_traffic_light',
    'recognize_traffic_light_hsv',
    'ros_image_to_bgr',
    'default_base_url',
    'default_model',
    'default_api_key',
]

LOGGER = logging.getLogger('doubao_vision')

DEFAULT_BASE_URL = 'https://ark.cn-beijing.volces.com/api/v3'
DEFAULT_MODEL = 'doubao-seed-2-0-lite-260428'
DEFAULT_API_KEY = os.environ.get('ARK_API_KEY', '').strip()

# HSV 阈值与 src/fishbot_multi/traffic_light_detector.py 保持一致：
# 红色跨 0°，拼两段 [0,10] + [170,180]；绿色 [40,85]；黄色 [15,35]。
RED_RANGES = (
    (np.array([0, 120, 90], np.uint8), np.array([10, 255, 255], np.uint8)),
    (np.array([170, 120, 90], np.uint8), np.array([180, 255, 255], np.uint8)),
)
GREEN_RANGE = (
    np.array([40, 100, 80], np.uint8),
    np.array([85, 255, 255], np.uint8),
)
YELLOW_RANGE = (
    np.array([15, 120, 120], np.uint8),
    np.array([35, 255, 255], np.uint8),
)
HSV_MIN_AREA_PX = 250.0

PROMPT = (
    '这是一张机器人小车前方摄像头拍到的场地照片。请判断画面中是否有人行横道'
    '/路口交通信号灯，以及当前亮灯的颜色。\n'
    '只输出一个英文单词，不要解释、不要标点：RED / GREEN / YELLOW / UNKNOWN。\n'
    '规则：红灯亮输出 RED；绿灯亮输出 GREEN；黄灯亮输出 YELLOW；'
    '看不到灯、灯被遮挡、画面过暗或无法判断时输出 UNKNOWN。'
)

# 从模型自由文本里提取关键字；顺序上先认明确的整词，再认中文，最后才认
# 裸英文子串（避免 UNKNOWN 里含 GREEN 之类误命中）。
_KEYWORD_PATTERNS = (
    ('RED', (r'\bRED\b', r'红灯', r'红色')),
    ('GREEN', (r'\bGREEN\b', r'绿灯', r'绿色')),
    ('YELLOW', (r'\bYELLOW\b', r'黄灯', r'黄色')),
)


def default_api_key():
    """按 ARK_API_KEY → OPENAI_API_KEY → FISHBOT_LLM_KEY → 内置默认 Key 顺序取视觉 key。"""
    return (os.environ.get('ARK_API_KEY')
            or os.environ.get('OPENAI_API_KEY')
            or os.environ.get('FISHBOT_LLM_KEY')
            or DEFAULT_API_KEY).strip()


def default_base_url():
    return (os.environ.get('DOUBAO_BASE_URL') or DEFAULT_BASE_URL).strip()


def default_model():
    return (os.environ.get('DOUBAO_MODEL') or DEFAULT_MODEL).strip()


def _parse_verdict(text):
    """把模型返回的文本解析成 RED / GREEN / YELLOW / UNKNOWN。

    先剥代码块、去首尾标点；再做整词匹配；仍没有就返回 UNKNOWN。
    同时识别中文“红灯/红灯亮”等说法。
    """
    if text is None:
        return 'UNKNOWN'
    txt = str(text).strip()
    txt = re.sub(r'^```(?:\w+)?\s*|\s*```$', '', txt).strip()
    upper = txt.upper()
    for name, patterns in _KEYWORD_PATTERNS:
        for pat in patterns:
            if re.search(pat, upper):
                return name
    return 'UNKNOWN'


def _encode_jpeg_data_url(bgr_image):
    """cv2.imencode('.jpg') → base64 data URL。空图直接抛 ValueError。"""
    if bgr_image is None:
        raise ValueError('bgr_image is None')
    img = np.asarray(bgr_image)
    if img.size == 0:
        raise ValueError('bgr_image is empty')
    ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
    if not ok:
        raise ValueError('cv2.imencode(.jpg) 失败')
    b64 = base64.b64encode(buf.tobytes()).decode('ascii')
    return f'data:image/jpeg;base64,{b64}'


def _extract_content(data):
    try:
        content = data['choices'][0]['message']['content']
    except (KeyError, IndexError, TypeError) as exc:
        raise ValueError(f'返回结构不对：{str(data)[:300]}') from exc
    if isinstance(content, list):  # 多模态返回（content 可能是分段数组）
        content = ' '.join(
            part.get('text', '') for part in content if isinstance(part, dict))
    return str(content)


def recognize_traffic_light(bgr_image, api_key=None, base_url=None,
                            model=None, timeout=8.0):
    """调用火山方舟 OpenAI 兼容 /chat/completions 识别红绿灯。

    参数为空时读环境变量（见模块文档）。成功返回 ``RED/GREEN/YELLOW/UNKNOWN``，
    任何异常都记录日志并返回 ``UNKNOWN``（不抛异常，调用方按“无法判断”处理）。
    """
    key = (api_key if api_key is not None else '').strip() or default_api_key()
    base = (base_url or '').strip() or default_base_url()
    mdl = (model or '').strip() or default_model()

    if not key:
        LOGGER.warning('豆包识别缺少 API Key：请设置 OPENAI_API_KEY 或 FISHBOT_LLM_KEY')
        return 'UNKNOWN'
    if not base:
        LOGGER.warning('豆包识别缺少 base_url')
        return 'UNKNOWN'
    if not mdl:
        LOGGER.warning('豆包识别缺少 model')
        return 'UNKNOWN'

    try:
        data_url = _encode_jpeg_data_url(bgr_image)
    except Exception as exc:  # noqa: BLE001 - 图片编码失败不外抛
        LOGGER.error('红绿灯图片编码失败：%s', exc)
        return 'UNKNOWN'

    url = base.rstrip('/') + '/chat/completions'
    payload = {
        'model': mdl,
        'temperature': 0.0,
        'max_tokens': 8,
        'messages': [{
            'role': 'user',
            'content': [
                {'type': 'text', 'text': PROMPT},
                {'type': 'image_url', 'image_url': {'url': data_url}},
            ],
        }],
    }
    body = json.dumps(payload).encode('utf-8')
    headers = {
        'Content-Type': 'application/json',
        'Authorization': f'Bearer {key}',
    }
    req = urllib.request.Request(url, data=body, headers=headers, method='POST')
    try:
        with urllib.request.urlopen(req, timeout=float(timeout)) as resp:
            raw = resp.read().decode('utf-8', errors='replace')
    except urllib.error.HTTPError as exc:
        detail = exc.read().decode('utf-8', errors='replace')[:300]
        LOGGER.error('豆包 HTTP %s：%s', exc.code, detail)
        return 'UNKNOWN'
    except Exception as exc:  # noqa: BLE001 - 连接失败/超时都按无法判断
        LOGGER.error('豆包请求失败：%s', exc)
        return 'UNKNOWN'

    try:
        parsed = json.loads(raw)
        content = _extract_content(parsed)
    except Exception as exc:  # noqa: BLE001
        LOGGER.error('豆包返回解析失败：%s', exc)
        return 'UNKNOWN'

    verdict = _parse_verdict(content)
    LOGGER.info('豆包原文=%r -> %s', content[:80], verdict)
    return verdict


# ------------------------------------------------------------------ 本地 HSV
def recognize_traffic_light_hsv(bgr_image, min_area_px=HSV_MIN_AREA_PX):
    """本地 HSV 颜色识别（不联网），返回 RED / GREEN / YELLOW / UNKNOWN。

    取最大色块轮廓，面积 >= min_area_px 才算看见，和三车 detector 一致。
    """
    if bgr_image is None:
        return 'UNKNOWN'
    img = np.asarray(bgr_image)
    if img.size == 0:
        return 'UNKNOWN'
    if img.ndim == 2:
        img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

    masks = {}
    red = cv2.inRange(hsv, RED_RANGES[0][0], RED_RANGES[0][1])
    for lo, hi in RED_RANGES[1:]:
        red = cv2.bitwise_or(red, cv2.inRange(hsv, lo, hi))
    masks['RED'] = red
    masks['GREEN'] = cv2.inRange(hsv, GREEN_RANGE[0], GREEN_RANGE[1])
    masks['YELLOW'] = cv2.inRange(hsv, YELLOW_RANGE[0], YELLOW_RANGE[1])

    best = 'UNKNOWN'
    best_area = 0.0
    for name, mask in masks.items():
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
        if not cnts:
            continue
        area = max(cv2.contourArea(c) for c in cnts)
        if area >= float(min_area_px) and area > best_area:
            best_area = area
            best = name
    return best


# ---------------------------------------------------------- ROS Image → BGR
def ros_image_to_bgr(msg):
    """纯 ROS sensor_msgs/Image 转 BGR numpy（不依赖 cv_bridge）。

    支持 rgb8 / bgr8 / mono8 / 8UC1 / yuyv（含 yuyv422）/ rgba8 / bgra8。
    不支持的编码返回 None。
    """
    enc = str(getattr(msg, 'encoding', '') or '').lower()
    height = int(getattr(msg, 'height', 0) or 0)
    width = int(getattr(msg, 'width', 0) or 0)
    if height <= 0 or width <= 0:
        return None
    data = msg.data
    buf = np.frombuffer(data, dtype=np.uint8)

    if enc in ('bgr8', 'rgb8'):
        row = width * 3
        step = int(msg.step) if int(getattr(msg, 'step', 0) or 0) >= row else row
        img = buf.reshape((height, step))[:, :row].reshape(height, width, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == 'rgb8' else img.copy()

    if enc in ('bgra8', 'rgba8'):
        row = width * 4
        step = int(msg.step) if int(getattr(msg, 'step', 0) or 0) >= row else row
        img = buf.reshape((height, step))[:, :row].reshape(height, width, 4)
        code = cv2.COLOR_BGRA2BGR if enc == 'bgra8' else cv2.COLOR_RGBA2BGR
        return cv2.cvtColor(img, code)

    if enc in ('mono8', '8uc1'):
        step = int(msg.step) if int(getattr(msg, 'step', 0) or 0) >= width else width
        img = buf.reshape((height, step))[:, :width]
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)

    if enc in ('yuyv', 'yuyv422', 'yuv422'):
        row = width * 2
        step = int(msg.step) if int(getattr(msg, 'step', 0) or 0) >= row else row
        img = buf.reshape((height, step))[:, :row].reshape(height, width, 2)
        return cv2.cvtColor(img, cv2.COLOR_YUV2BGR_YUYV)

    return None


# --------------------------------------------------------------- 独立自测
def _self_test():
    """不依赖 ROS 的最小自检：造一张纯色图跑 HSV 与 key 缺失分支。"""
    logging.basicConfig(level=logging.INFO)
    green = np.full((120, 160, 3), (0, 200, 0), np.uint8)
    red = np.full((120, 160, 3), (0, 0, 220), np.uint8)
    print('HSV green ->', recognize_traffic_light_hsv(green))
    print('HSV red   ->', recognize_traffic_light_hsv(red))
    print('parse check:', _parse_verdict('GREEN'), _parse_verdict('红灯'),
          _parse_verdict('UNKNOWN'))


if __name__ == '__main__':
    _self_test()
