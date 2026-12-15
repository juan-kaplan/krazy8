from setuptools import find_packages, setup

package_name = "krazy8_control"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="juan-kaplan",
    maintainer_email="jkaplan@udesa.edu.ar",
    description="Flight nodes of the Crazyflie swarm mission (planner, follower, commander, mission, safety, world view).",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "commander_node = krazy8_control.commander_node:main",
            "follower_node = krazy8_control.follower_node:main",
            "mission_node = krazy8_control.mission_node:main",
            "planner_node = krazy8_control.planner_node:main",
            "safety_node = krazy8_control.safety_node:main",
            "world_view_node = krazy8_control.world_view_node:main",
        ]
    },
)
