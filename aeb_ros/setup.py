"""aeb_ros: nodo del AEB de El Fantástico (modo sombra por defecto). Incluye aeb_core.

    colcon build --packages-select aeb_ros
    ros2 launch aeb_ros aeb.launch.py
"""
from glob import glob

from setuptools import setup

setup(
    name="aeb_ros",
    version="0.1.0",
    packages=["aeb_ros", "aeb_core"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/aeb_ros"]),
        ("share/aeb_ros", ["package.xml"]),
        ("share/aeb_ros/config", glob("config/*.yaml")),
        ("share/aeb_ros/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Nodo ROS 2 del AEB de El Fantástico",
    license="Proprietary",
    entry_points={"console_scripts": ["aeb_node = aeb_ros.aeb_node:main",
                                     "aeb_can = aeb_ros.can_node:main",
                                     "aeb_node_can = aeb_ros.can_node:main_juntos"]},
)
