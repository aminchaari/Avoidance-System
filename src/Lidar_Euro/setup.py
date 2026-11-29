"""
setup.py — ROS 2 ament_python package descriptor for Lidar_Euro.
Registers all 5 executable nodes (old beacon_locator + 4 new avoidance nodes).
"""
import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'lidar_localization'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    package_data={
        'Lidar_Euro': ['rshow/*'],
    },
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='amin',
    maintainer_email='mohamedaminechaari06@gmail.com',
    description='Eurobot lidar beacon detection and avoidance system',
    license='MIT',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            # Legacy standalone beacon locator
            'beacon_locator = Lidar_Euro.beacon_locator:main',
            # New pipeline nodes
            'ld19_detection = Lidar_Euro.ld19_detection:main',
            'a1_detection = Lidar_Euro.a1_detection:main',
            'beacon_detection_node = Lidar_Euro.beacon_detection:main',
            'tracker_node = Lidar_Euro.tracker_node:main',
            'safety_node = Lidar_Euro.safety_node:main',
            'avoidance_node = Lidar_Euro.avoidance_node:main',
            # RShow Studio & Simulator
            'rshow_node = Lidar_Euro.rshow_node:main',
            # Ditchable bench simulation nodes (STM32 & Lidar)
            'lidar_mimic_node = Lidar_Euro.lidar_mimic_node:main',
            'stm32_mimic_node = Lidar_Euro.stm32_mimic_node:main',
            # Calibration nodes
            'calib_velocity_compare = Lidar_Euro.calib.calib_velocity_compare:main',
            'calib_lidar_yaw = Lidar_Euro.calib.calib_lidar_yaw:main',
            'calib_position_error = Lidar_Euro.calib.calib_position_error:main',
        ],
    },
)
