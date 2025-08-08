from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'mujoco_drone_simulation'

def package_files(directory):
    paths = []
    for path in glob(os.path.join(directory, '**'), recursive=True):
        if os.path.isfile(path):
            # Relativize file path and install to the right folder inside share/<package_name>/
            install_path = os.path.join('share', package_name, os.path.dirname(path))
            paths.append((install_path, [path]))
    return paths

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(include=[package_name, package_name + '.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + package_files('assets'),
    install_requires=[
        'setuptools',
        'mujoco',
        'numpy',
    ],
    zip_safe=True,
    maintainer='tanay',
    maintainer_email='ts765147@gmail.com',
    description='MuJoCo drone simulation package for ROS 2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sim_start = mujoco_drone_simulation.sim_start:main',
            'generate_scene = mujoco_drone_simulation.generate_scene:main',
        ],
    },
)
