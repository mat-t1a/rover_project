from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'rover_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'behavior_trees'), glob('behavior_trees/*.xml')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='Sample mission of the rover as a Behavior Tree (py_trees): exploration, approach '
                'in reverse, pick and place by Armando, sample map of the SLAM',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'fra2mo_mission_node = rover_mission.fra2mo_mission_node:main',
            'armando_pick_place_server = rover_mission.armando_pick_place_server:main',
            'sample_registry_node = rover_mission.sample_registry_node:main',
        ],
    },
)
