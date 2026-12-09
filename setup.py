from glob import glob

from setuptools import find_packages, setup

package_name = "patrol_robot"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Anjali Komaranchath",
    maintainer_email="291947852+anjalirosie@users.noreply.github.com",
    description="ROS 2 patrol robot with a 2D lidar simulator and obstacle avoidance",
    license="MIT",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "sim_node = patrol_robot.sim_node:main",
            "patrol_node = patrol_robot.patrol_node:main",
        ],
    },
)
