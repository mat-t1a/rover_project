from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'rover_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='Perception of the rover: coloured samples (eye-in-hand camera of Armando, D435 '
                'of Fra2mo) and ArUco markers of the container (aruco_ros, camera of Armando)',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'sample_detector_node = rover_perception.sample_detector_node:main',
        ],
    },
)
