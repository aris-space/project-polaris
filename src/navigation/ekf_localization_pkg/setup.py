import os
from glob import glob
from setuptools import find_packages, setup

package_name = "ekf_localization_pkg"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="root",
    maintainer_email="todo@example.com",
    description="robot_localization launch and config for local EKF",
    license="TODO: License declaration",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "gnss_datum_watchdog = ekf_localization_pkg.gnss_datum_watchdog:main",
            "global_ekf_to_navsatfix = ekf_localization_pkg.global_ekf_to_navsatfix:main",
            "odometry_validator = ekf_localization_pkg.odometry_validator:main",
            "gnss_anchored_pose = ekf_localization_pkg.gnss_anchored_pose:main",
            "navsatfix_marker = ekf_localization_pkg.navsatfix_marker:main",
            "imu_yaw_correction = ekf_localization_pkg.imu_yaw_correction:main",
            "calibration_monitor = ekf_localization_pkg.calibration_monitor:main",
            "heading_check = ekf_localization_pkg.heading_check:main",
            "dual_gnss_heading = ekf_localization_pkg.dual_gnss_heading:main",
            "ekf_ready = ekf_localization_pkg.ekf_ready:main",
            "ekf_offline_diagnostic = ekf_localization_pkg.ekf_offline_diagnostic:main",
            "thruster_velocity_estimator = ekf_localization_pkg.thruster_velocity_estimator:main",
            "gps_odom_cov_floor = ekf_localization_pkg.gps_odom_cov_floor:main",
            "pressure_pose_frame_fix = ekf_localization_pkg.pressure_pose_frame_fix:main",
            "gps_to_map_position = ekf_localization_pkg.gps_to_map_position:main",
            "topic_rate_probe = ekf_localization_pkg.topic_rate_probe:main",
            "tf_rate_probe = ekf_localization_pkg.tf_rate_probe:main",
            "sbl_position_filter = ekf_localization_pkg.sbl_position_filter:main",
            "sbl_corrected_fix = ekf_localization_pkg.sbl_corrected_fix:main",
        ],
    },
)
