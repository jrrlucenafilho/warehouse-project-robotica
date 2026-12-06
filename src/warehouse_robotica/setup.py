from glob import glob
import os

from setuptools import setup

package_name = "warehouse_robotica"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "urdf"), glob("urdf/*")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Equipe Warehouse Robotica",
    maintainer_email="robotica@example.com",
    description="Planejamento e navegacao autonoma no AWS RoboMaker Small Warehouse",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "task_planner = warehouse_robotica.task_planner:main",
            "startup_supervisor = warehouse_robotica.startup_supervisor:main",
            "tf_tree = warehouse_robotica.tf_tree:main",
        ]
    },
)
