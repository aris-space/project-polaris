from glob import glob

from setuptools import find_packages, setup

package_name = "acados_smoke_test"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ridhchoudhury",
    maintainer_email="ridh.choudhury@aris-space.ch",
    description="Minimal acados node to check acados at runtime next to the full vehicle stack",
    license="TODO: License declaration",
    entry_points={
        "console_scripts": [
            "acados_smoke_node = acados_smoke_test.acados_smoke_node:main",
        ],
    },
)
