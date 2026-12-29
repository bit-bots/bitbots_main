import glob

from setuptools import find_packages, setup

package_name = "bitbots_2d_sim"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob.glob("launch/*.launch.py") + glob.glob("launch/*.launch")),
        ("share/" + package_name + "/config", glob.glob("config/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Hamburg Bit-Bots",
    maintainer_email="info@bit-bots.de",
    description="Lightweight pure-Python 2D kinematic soccer simulator.",
    license="MIT",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "sim_2d = bitbots_2d_sim.sim_node:main",
        ],
    },
)
