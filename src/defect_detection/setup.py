from glob import glob
import os

from setuptools import find_namespace_packages, setup

package_name = 'defect_detection'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_namespace_packages(
        include=[package_name, package_name + '.*'],
        exclude=['test'],
    ),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='avaradar',
    maintainer_email='arunvaradarajan3@gmail.com',
    description='ROS 2 depth-camera mapping, frontier exploration, and scan-planning nodes.',
    license='Apache-2.0',
    # Copyright (c) 2026 Texas Department of Transportation (TxDOT)
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'spot_depth_cloud = '
            'defect_detection.field.spot_depth_cloud:main',
            'pointcloud_to_occupancy = '
            'defect_detection.field.pointcloud_to_occupancy:main',
            'cloud_recorder = '
            'defect_detection.field.cloud_recorder:main',
            'operator_console_bridge = '
            'defect_detection.field.operator_console_bridge:main',
            'infrastructure_planner = '
            'defect_detection.field.infrastructure_planner:main',
            'scan_planner = '
            'defect_detection.field.scan_planner:main',
            'robot_goal_bridge = '
            'defect_detection.field.robot_goal_bridge:main',
            'spot_localization_bridge = '
            'defect_detection.field.spot_localization_bridge:main',
            'navx_imu_bridge = '
            'defect_detection.field.navx_imu_bridge:main',
            'mission_manager = '
            'defect_detection.field.mission_manager:main',
        ],
    },
)
