from setuptools import find_packages, setup

package_name = "manipulapy_ros"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "ManipulaPy>=1.3.2"],
    zip_safe=True,
    maintainer="Mohamed Aboelnasr",
    maintainer_email="aboelnasr1997@gmail.com",
    description="rclpy nodes wrapping ManipulaPy: IK, FK, dynamics, manipulability.",
    license="AGPL-3.0-or-later",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            # STUBS — node implementations pending design Section 3.
            # "ik_service = manipulapy_ros.ik_service:main",
            # "dynamics_service = manipulapy_ros.dynamics_service:main",
            # "manipulability_monitor = manipulapy_ros.manipulability_monitor:main",
        ],
    },
)
