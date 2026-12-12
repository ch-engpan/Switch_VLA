from setuptools import setup

import os 
from glob import glob

package_name = 'input_devices'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'mixer_controller'), glob('*.config.json'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kaijunge',
    maintainer_email='kai.junge@epfl.ch',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mixer_controller_node = input_devices.mixer_controller_node:main',
            'gamepad_controller_node = input_devices.gamepad_controller_node:main',
            'testground_node = input_devices.testground_node:main'
        ],
    },
)
