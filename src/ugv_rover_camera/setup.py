import os
from glob import glob

from setuptools import setup

package_name = "ugv_rover_camera"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Oliver Neumann",
    maintainer_email="Oliver.Neumann@dlr.de",
    description="JPEG frames from the UGV Rover camera.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "camera = ugv_rover_camera.camera_node:main",
        ],
    },
)
