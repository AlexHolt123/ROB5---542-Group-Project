# ORIGIN: NEW - written for ROB5 (standard ament_python template).
# Package metadata and console entry points for the hand driver.
from glob import glob

from setuptools import find_packages, setup

package_name = 'hand_driver'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    package_data={'hand_driver.legacy': ['DynamixelJSON/*.json']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Elias',
    maintainer_email='ehagedornhansen@gmail.com',
    description='Actuator interface for the ROB5 tactile hand',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'hand_driver_node = hand_driver.hand_driver_node:main',
            'tactile_sim_node = hand_driver.tactile_sim_node:main',
        ],
    },
)
