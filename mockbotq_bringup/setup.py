import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'mockbotq_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')
         + ['../q_ros_base/sketch/mockbotq_config.h']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ARLunan',
    maintainer_email='arlunan@ieee.org',
    description='Base controller bringup for MockBOTQ on the Arduino VENTUNO Q',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'base_controller = mockbotq_bringup.base_controller:main',
            'imu_node = mockbotq_bringup.imu_node:main',
            'ultrasonic_node = mockbotq_bringup.ultrasonic_node:main',
            'power_node = mockbotq_bringup.power_node:main',
            'distance_test = mockbotq_bringup.distance_test:main',
            'detection_overlay = mockbotq_bringup.detection_overlay:main',
        ],
    },
)
