# ORIGIN: NEW (standard ament_python template).
from glob import glob

from setuptools import find_packages, setup

package_name = 'hand_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Elias',
    maintainer_email='ehagedornhansen@gmail.com',
    description='Launch file that starts the whole ROB5 tactile hand system',
    license='Apache-2.0',
    entry_points={'console_scripts': []},
)
