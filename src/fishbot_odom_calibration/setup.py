import os
from glob import glob

from setuptools import find_packages, setup


package_name = "fishbot_odom_calibration"


setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="yzh",
    maintainer_email="2393428109@qq.com",
    description="FishBot odometry calibration tools using RF2O laser odometry.",
    license="Apache-2.0",
    extras_require={
        "test": ["pytest"],
    },
    entry_points={
        "console_scripts": [
            "rf2o_odom_calibrator = fishbot_odom_calibration.rf2o_odom_calibrator:main",
        ],
    },
)
