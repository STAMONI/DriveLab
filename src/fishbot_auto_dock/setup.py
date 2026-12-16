from glob import glob
import os

from setuptools import setup


package_name = 'fishbot_auto_dock'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yzh',
    maintainer_email='2393428109@qq.com',
    description='Independent laser guided charging dock for FishBot V2.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'dock_node = fishbot_auto_dock.dock_node:main',
        'calibrate = fishbot_auto_dock.calibrate:main',
        'save_staging_pose = fishbot_auto_dock.save_staging_pose:main',
    ]},
)
