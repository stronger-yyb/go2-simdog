from glob import glob
import os

from setuptools import find_packages, setup


package_name = "go2_state_adapter"


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        (
            "share/" + package_name,
            ["package.xml"],
        ),
        (
            os.path.join("share", package_name, "launch"),
            glob("launch/*.launch.py"),
        ),
        (
            os.path.join("share", package_name, "config"),
            glob("config/*.yaml"),
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="hachimi",
    maintainer_email="hachimi@example.com",
    description="State interface adapter for Go2 and SCAN-Planner",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "state_adapter_node = "
            "go2_state_adapter.state_adapter_node:main",
            "ground_truth_tf_node = "
            "go2_state_adapter.ground_truth_tf_node:main",
        ],
    },
)
