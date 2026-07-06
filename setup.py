from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'drone_system'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/params.yaml']),
        (os.path.join('share', package_name, 'launch'),
        glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ron',
    maintainer_email='ronikparashar123@gmail.com',
    description='Car Tracking',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'car_mover = drone_system.car_mover:main',
            'car_position_bridge = drone_system.car_position_bridge:main',
            'drone_controller = drone_system.drone_controller:main',
            'follower = drone_system.follower:main',
            'follower_test = drone_system.follower_test:main',
        ],
    },
)
