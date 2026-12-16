import os
from glob import glob

from setuptools import find_packages, setup


package_name = "sherpa_onnx_ros2"


def package_files(directory: str):
    paths = []
    for root, _, filenames in os.walk(directory):
        if not filenames:
            continue
        install_dir = os.path.join("share", package_name, root)
        file_paths = [os.path.join(root, name) for name in filenames]
        paths.append((install_dir, file_paths))
    return paths


setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ]
    + package_files("models"),
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="yzh",
    maintainer_email="2393428109@qq.com",
    description="ROS2 wrapper package for sherpa-onnx ASR, TTS, KWS, and VAD.",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "kws_node = sherpa_onnx_ros2.kws_node:main",
            "vad_node = sherpa_onnx_ros2.vad_node:main",
            "asr_node = sherpa_onnx_ros2.asr_node:main",
            "tts_node = sherpa_onnx_ros2.tts_node:main",
        ],
    },
)
