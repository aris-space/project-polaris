from glob import glob

from setuptools import find_packages, setup

package_name = "gnss_bringup_pkg"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="root",
    maintainer_email="buehlern@student.ethz.ch",
    description="Project-local GNSS wrapper launch and configuration.",
    license="TODO: License declaration",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "fix_qos_bridge = gnss_bringup_pkg.fix_qos_bridge:main",
            "ubx_serial_gnss = gnss_bringup_pkg.ubx_serial_gnss:main",
            "gnss_selector = gnss_bringup_pkg.gnss_selector:main",
        ],
    },
)
