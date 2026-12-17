from glob import glob

from setuptools import find_packages, setup

package_name = 'fishbot_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yzh',
    maintainer_email='2393428109@qq.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'tf_pub = fishbot_bringup.tf_pub:main',
            'localization_refiner = fishbot_bringup.localization_refiner:main',
            'set_initial_pose = fishbot_bringup.set_initial_pose:main',
            'charge_relocalizer = fishbot_bringup.charge_relocalizer:main',
        ],
    },
)
