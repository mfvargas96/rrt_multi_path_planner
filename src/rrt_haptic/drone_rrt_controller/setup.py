from setuptools import setup
import os
from glob import glob

package_name = 'drone_rrt_controller'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mario',
    maintainer_email='mario@example.com',
    description='Controlador RRT para navegación autónoma de drones',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rrt_controller = drone_rrt_controller.rrt_controller_node:main',
            'test_controller = drone_rrt_controller.test_controller:main',
        ],
    },
)
