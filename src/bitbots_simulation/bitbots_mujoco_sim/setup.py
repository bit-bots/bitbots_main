import glob

from setuptools import find_packages, setup

package_name = "bitbots_mujoco_sim"


setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob.glob("launch/*.launch.py") + glob.glob("launch/*.launch")),
        ("share/" + package_name + "/xml", glob.glob("xml/*.xml")),
        ("share/" + package_name + "/xml/assets", glob.glob("xml/assets/*.png")),
        ("share/" + package_name + "/xml/assets/ball", glob.glob("xml/assets/ball/*.png")),
        ("share/" + package_name + "/xml/assets/backgrounds", glob.glob("xml/assets/backgrounds/*.png")),
        ("share/" + package_name + "/xml/assets/meshes", glob.glob("xml/assets/meshes/*.STL")),
        ("share/" + package_name + "/xml/assets/meshes", glob.glob("xml/assets/meshes/*.OBJ")),
        ("share/" + package_name + "/xml/assets/meshes_simple", glob.glob("xml/assets/meshes_simple/*.STL")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="22maschal",
    maintainer_email="22maschal@todo.todo",
    description="TODO: Package description",
    license="TODO: License declaration",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "sim = bitbots_mujoco_sim.main:main",
            "localization_faker = bitbots_mujoco_sim.localization_faker:main",
            "motion_faker = bitbots_mujoco_sim.motion_faker:main",
            "perception_faker = bitbots_mujoco_sim.perception_faker:main",
            "field_publisher = bitbots_mujoco_sim.field_publisher:main",
        ],
    },
)
