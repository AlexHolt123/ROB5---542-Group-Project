# ORIGIN: NEW (standard ament_python template).
from glob import glob

from setuptools import find_packages, setup

package_name = 'hand_ui'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Grasp presets from the old project, copied to ~/.ros/hand_ui on first start.
        ('share/' + package_name + '/user_motions', glob('user_motions/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Elias',
    maintainer_email='ehagedornhansen@gmail.com',
    description='PyQt5 user interface for the ROB5 tactile hand',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'hand_ui_node = hand_ui.hand_ui_node:main',
        ],
    },
)
