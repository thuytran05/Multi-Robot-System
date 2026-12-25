from setuptools import find_packages, setup

package_name = "amr_fleet_adapter"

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
    description="Open-RMF fleet adapter and traffic coordinator for warehouse_amr_system.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "fleet_adapter_node = amr_fleet_adapter.fleet_adapter_node:main",
        ],
    },
)
