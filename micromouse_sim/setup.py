from setuptools import setup
import os
from glob import glob

package_name = 'micromouse_sim'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@construct.ros',
    description='Micromouse maze solving simulation',
    license='MIT',
    entry_points={
        'console_scripts': [
            'flood_fill_solver = micromouse_sim.flood_fill_solver:main',
            'mouse_controller = micromouse_sim.mouse_controller:main',
            'maze_visualizer = micromouse_sim.maze_visualizer:main',
            'maze_generator = micromouse_sim.maze_generator:main',
        ],
    },
)