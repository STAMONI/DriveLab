#!/usr/bin/env python3
"""独立验证豆包多模态红绿灯识别。

用法：
    python3 demo_teach/test_doubao_light.py --image /path/to/light.jpg
    python3 demo_teach/test_doubao_light.py --ros-topic /image
    python3 demo_teach/test_doubao_light.py --ros-topic /image --light-mode hsv

环境变量（不传参数时）：
    OPENAI_API_KEY / FISHBOT_LLM_KEY
    DOUBAO_BASE_URL  默认 https://ark.cn-beijing.volces.com/api/v3
    DOUBAO_MODEL     默认 doubao-1.5-vision-pro-32k

输出识别结果（RED/GREEN/YELLOW/UNKNOWN）和耗时；同时跑一遍 HSV 备选做对照。
"""

import argparse
import os
import sys
import time

import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from doubao_vision import (  # noqa: E402
    default_api_key, default_base_url, default_model,
    recognize_traffic_light, recognize_traffic_light_hsv, ros_image_to_bgr,
)


def _grab_ros_image(topic, timeout=10.0):
    """订阅一次话题取一帧 BGR；超时返回 None。"""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node('test_doubao_light')
    got = {'img': None}

    def _cb(msg):
        if got['img'] is None:
            got['img'] = ros_image_to_bgr(msg)

    node.create_subscription(Image, topic, _cb, qos_profile_sensor_data)
    deadline = time.time() + float(timeout)
    try:
        while time.time() < deadline and got['img'] is None:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return got['img']


def main(argv=None):
    ap = argparse.ArgumentParser(description='豆包红绿灯识别离线/在线验证')
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--image', help='本地图片路径（jpg/png）')
    src.add_argument('--ros-topic', help='ROS Image 话题，例如 /image')
    ap.add_argument('--light-mode', choices=('doubao', 'hsv'), default='doubao',
                    help='识别方式，默认 doubao')
    ap.add_argument('--api-key', default='', help='默认读环境变量')
    ap.add_argument('--base-url', default='', help='默认读 DOUBAO_BASE_URL')
    ap.add_argument('--model', default='', help='默认读 DOUBAO_MODEL')
    ap.add_argument('--timeout', type=float, default=8.0)
    ap.add_argument('--show', action='store_true', help='弹窗显示图片')
    args = ap.parse_args(argv)

    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            print(f'读取图片失败：{args.image}')
            return 2
    else:
        print(f'等待 {args.ros_topic} 一帧...')
        img = _grab_ros_image(args.ros_topic)
        if img is None:
            print(f'超时没拿到 {args.ros_topic} 的图像帧')
            return 2

    print(f'图像尺寸：{img.shape[1]}x{img.shape[0]}')
    if args.show:
        cv2.imshow('test_doubao_light', img)
        cv2.waitKey(1)

    if args.light_mode == 'doubao':
        key = args.api_key or default_api_key()
        base = args.base_url or default_base_url()
        model = args.model or default_model()
        print(f'豆包：base_url={base} model={model} key={"有" if key else "缺"}')
        t0 = time.time()
        verdict = recognize_traffic_light(
            img, api_key=args.api_key or None,
            base_url=args.base_url or None, model=args.model or None,
            timeout=args.timeout)
        dt = time.time() - t0
        print(f'豆包结果：{verdict}（{dt:.2f}s）')
    else:
        verdict = recognize_traffic_light_hsv(img)
        print(f'HSV 结果：{verdict}')

    print(f'HSV 对照：{recognize_traffic_light_hsv(img)}')
    if args.show:
        cv2.waitKey(0)
        cv2.destroyAllWindows()
    return 0 if verdict != 'UNKNOWN' else 1


if __name__ == '__main__':
    sys.exit(main())
