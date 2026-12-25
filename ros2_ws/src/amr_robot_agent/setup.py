from setuptools import find_packages, setup

package_name = "amr_robot_agent"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="thuytran05",
    maintainer_email="chimcanhcut790@gmail.com",
    description="Per-robot autonomous AMR agent with safety guard, battery model, and Nav2 execution.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "robot_agent_node = amr_robot_agent.robot_agent_node:main",
        ],
    },
)
