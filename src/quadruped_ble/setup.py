from glob import glob
from setuptools import find_packages, setup


package_name = "quadruped_ble"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/assets", glob("assets/*")),
        ("share/" + package_name + "/config", glob("config/*")),
        ("share/" + package_name + "/systemd", glob("systemd/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="dev",
    maintainer_email="dev@example.com",
    description="BlueZ GATT bridge for quadruped control on ROS 2 Humble.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "quadruped_ble_node = quadruped_ble.gatt_server:main",
        ],
    },
)
