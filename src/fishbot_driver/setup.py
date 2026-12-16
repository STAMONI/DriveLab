import os
from glob import glob

from setuptools import find_packages, setup


package_name = "fishbot_driver"


setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="yzh",
    maintainer_email="2393428109@qq.com",
    description="FishBot V2 ROS2 driver package for base, camera, and audio.",
    license="Apache-2.0",
    extras_require={
        "test": ["pytest"],
    },
    entry_points={
        "console_scripts": [
            "base_driver = fishbot_driver.base_driver:main",
            "camera_driver = fishbot_driver.camera_driver:main",
            "audio_driver = fishbot_driver.audio_driver:main",
            "audio_file_player = fishbot_driver.audio_file_player:main",
            "audio_mic_player = fishbot_driver.audio_mic_player:main",
            "audio_spk_talker = fishbot_driver.audio_spk_talker:main",
        ],
    },
)
