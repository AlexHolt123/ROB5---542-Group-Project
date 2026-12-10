# Defines the ROS 2 package metadata and console entry point for grasp control.
from setuptools import find_packages, setup

package_name = 'TH_tactile_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='alexanderholt',
    maintainer_email='aholt24@student.aau.dk',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'grasp_control_node = TH_tactile_control.grasp_control_node:main',
            'force_controller_node = TH_tactile_control.force_controller_node:main',
        ],
    },
)
