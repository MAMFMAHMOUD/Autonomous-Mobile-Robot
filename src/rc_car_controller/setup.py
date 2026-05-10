from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'rc_car_controller'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='RC Car Team',
    maintainer_email='user@robot.com',
    description='RC Car ROS2 controller with Nav2 integration',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rc_reader_node    = rc_car_controller.rc_reader_node:main',
            'mode_manager_node = rc_car_controller.mode_manager_node:main',
            'serial_bridge_node= rc_car_controller.serial_bridge_node:main',
        ],
    },
)
