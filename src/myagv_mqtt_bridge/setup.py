from glob import glob
import os
from setuptools import find_packages, setup

package_name = "myagv_mqtt_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="myagv2023",
    maintainer_email="myagv2023@screenhouse.local",
    description="Bidirectional MQTT bridge (Phase 2) for myAGV 2023 Smart Screenhouse",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mqtt_bridge_node = myagv_mqtt_bridge.mqtt_bridge_node:main",
        ],
    },
)
