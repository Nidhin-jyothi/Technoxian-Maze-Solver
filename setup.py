from setuptools import setup
from glob import glob
import os

package_name = 'maze_solver_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), [
            'launch/spawn_micromouse_launch.py'
        ]),
        (os.path.join('share', package_name, 'urdf'), [
            'urdf/robot.xacro'
        ]),
        (os.path.join('share', package_name, 'world'), glob('world/*.world')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nidhin',
    maintainer_email='nidhin@example.com',
    description='Micromouse simulation in ROS 2',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'micromouse_node = maze_solver_sim.micromouse_node:main',
            'node_maze_runner = maze_solver_sim.node_maze_runner:main',
            'node_obstacle_avoidance = maze_solver_sim.node_obstacle_avoidance:main',
        ],
    },
)

