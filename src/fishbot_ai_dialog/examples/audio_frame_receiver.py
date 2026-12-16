#!/usr/bin/env python3
"""
演示：订阅 AudioFrame 并处理音频数据
"""
import sys
import numpy as np
import rclpy
from rclpy.node import Node
from fishbot_msgs.msg import AudioFrame


class AudioFrameReceiver(Node):
    """接收和处理 AudioFrame 的演示节点"""
    
    def __init__(self):
        super().__init__('audio_frame_receiver')
        
        self.subscription = self.create_subscription(
            AudioFrame,
            '/audio/spk',
            self.audio_callback,
            10
        )
        
        self.frame_count = 0
        self.total_samples = 0
        self.sample_rate = 0
        
        self.get_logger().info('AudioFrame 接收演示已启动')
        self.get_logger().info('监听话题: /audio/spk')
    
    def audio_callback(self, msg: AudioFrame):
        """处理接收到的音频帧"""
        self.frame_count += 1
        self.sample_rate = msg.sample_rate
        
        # 提取音频数据
        audio_data = bytes(msg.data)
        samples = np.frombuffer(audio_data, dtype=np.int16).astype(np.float32) / 32768.0
        self.total_samples += len(samples)
        
        # 计算音频统计
        if len(samples) > 0:
            rms = np.sqrt(np.mean(samples ** 2))
            peak = np.max(np.abs(samples))
        else:
            rms = 0.0
            peak = 0.0
        
        # 第一帧输出详细信息
        if self.frame_count == 1:
            self.get_logger().info('\n' + '=' * 60)
            self.get_logger().info('收到第一个音频帧！')
            self.get_logger().info('=' * 60)
            self.get_logger().info(f'样本率: {msg.sample_rate} Hz')
            self.get_logger().info(f'通道数: {msg.channels}')
            self.get_logger().info(f'编码: {msg.encoding}')
            self.get_logger().info(f'Frame ID: {msg.header.frame_id}')
            self.get_logger().info(f'时间戳: {msg.header.stamp}')
            self.get_logger().info(f'数据长度: {len(msg.data)} 字节')
            self.get_logger().info('=' * 60)
        
        # 定期输出统计信息
        if self.frame_count % 10 == 0:
            duration_s = self.total_samples / self.sample_rate
            self.get_logger().info(
                f'帧数: {self.frame_count}, '
                f'总采样: {self.total_samples}, '
                f'时长: {duration_s:.2f}s, '
                f'RMS: {rms:.3f}, Peak: {peak:.3f}'
            )
    
    def print_stats(self):
        """打印统计信息"""
        if self.frame_count == 0:
            print('\n未收到任何音频帧')
            return
        
        duration_s = self.total_samples / self.sample_rate if self.sample_rate > 0 else 0
        print('\n' + '=' * 60)
        print('音频统计:')
        print('=' * 60)
        print(f'总帧数: {self.frame_count}')
        print(f'总采样数: {self.total_samples}')
        print(f'样本率: {self.sample_rate} Hz')
        print(f'时长: {duration_s:.2f} 秒')
        print(f'每帧大小: {self.total_samples // max(1, self.frame_count)} 采样')
        print('=' * 60)


def main():
    rclpy.init()
    
    print('=' * 60)
    print('AudioFrame 接收演示')
    print('=' * 60)
    print('等待来自 /audio/spk 的音频数据...')
    print('使用 Ctrl+C 停止\n')
    
    node = AudioFrameReceiver()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('\n\n停止接收...')
    finally:
        node.print_stats()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
