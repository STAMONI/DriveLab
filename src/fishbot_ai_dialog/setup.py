import os
from glob import glob

from setuptools import find_packages, setup


package_name = "fishbot_ai_dialog"


setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="yzh",
    maintainer_email="2393428109@qq.com",
    description="FishBot AI dialog node for wakeword-ASR-LLM-TTS pipeline.",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "llm_dialog_node = fishbot_ai_dialog.llm_dialog_node:main",
            "ai_tts_node = fishbot_ai_dialog.ai_tts_node:main",
        ],
    },
)
