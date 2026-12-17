import glob

from setuptools import find_packages, setup

package_name = 'fishbot_multi'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob.glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob.glob('config/*.yaml')),
        ('share/' + package_name + '/knowledge', glob.glob('knowledge/*.md')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yzh',
    maintainer_email='2393428109@qq.com',
    description='FishBot 多车同场（位姿广播 / 聚合 / 代价地图避让 / 超车协商）',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pose_broadcaster = fishbot_multi.pose_broadcaster:main',
            'peer_monitor = fishbot_multi.peer_monitor:main',
            'fake_peer = fishbot_multi.fake_peer:main',
            'peer_obstacle_cloud = fishbot_multi.peer_obstacle_cloud:main',
            'overtake_coordinator = fishbot_multi.overtake_coordinator:main',
            'safety_guard = fishbot_multi.safety_guard:main',
            'traffic_light_detector = fishbot_multi.traffic_light_detector:main',
            'voice_agent = fishbot_multi.voice.agent_node:main',
        ],
    },
)