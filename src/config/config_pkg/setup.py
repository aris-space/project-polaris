from setuptools import find_packages, setup
from glob import glob


package_name = 'config_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        # start_system.launch.py loads config/foxglove.yaml from the share directory.
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='buehlern@student.ethz.ch',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mavlink_debugger = config_pkg.mavlink_debugger:main',
            'recorder_controller = config_pkg.recorder_controller:main',
            'health_check = config_pkg.health_check:main',
            'startup_manager = config_pkg.startup_manager:main',
        ],
    },
)
