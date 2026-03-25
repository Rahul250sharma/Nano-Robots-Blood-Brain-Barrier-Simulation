from setuptools import setup
import os
from glob import glob

package_name = 'bbb_breach'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nanobot_team',
    maintainer_email='nanobot@example.com',
    description='Blood-Brain Barrier Breach Simulation for ROS 2 Jazzy',
    license='MIT',
    entry_points={
        'console_scripts': [
            'environment_node   = bbb_breach.environment_node:main',
            'robot_controller   = bbb_breach.robot_controller:main',
            'graph_node       = bbb_breach.graph_node:main',
        ],
    },
)
