from glob import glob
import os
from setuptools import find_packages, setup

package_name = "myagv_mission_fsm"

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
    description="Vertical 2x2 Graph Router (Dijkstra) and FSM for myAGV 2023",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mission_fsm_node = myagv_mission_fsm.mission_fsm_node:main",
        ],
    },
)
