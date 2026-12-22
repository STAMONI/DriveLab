import glob

from setuptools import find_packages, setup

package_name = 'fishbot_tasks'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob.glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob.glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='yzh',
    maintainer_email='2393428109@qq.com',
    description='FishBot 场景任务：接驳 / 取送货 / 施工区借道 / 坡道',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'mission_runner = fishbot_tasks.mission_runner:main',
            'slope_guard = fishbot_tasks.slope_guard:main',
            'construction_preview = fishbot_tasks.construction_preview:main',
            'landmark_capture = fishbot_tasks.landmark_capture:main',
        ],
    },
)