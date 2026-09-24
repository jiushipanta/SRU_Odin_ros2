import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'sru_nav_go2'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(where='src'),
    package_dir={'': 'src'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'models'), glob('models/*.onnx')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='SRU Navigation Port',
    maintainer_email='user@example.com',
    description='ROS 2 Humble SRU navigation controller for Go2 and Odin1.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sru_nav_node = sru_nav_go2.navigation_policy_node:main',
            'waypoint_runner = sru_nav_go2.waypoint_runner:main',
        ],
    },
)
