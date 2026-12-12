import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'adapt_hand_driver'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    py_modules=[
        'adapt_hand_driver.hand_regulator',
        'adapt_hand_driver.motor_regulator'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*')),
        (os.path.join('share', package_name, 'rviz_config'), glob('rviz_config/*')),
        (os.path.join('share', package_name, 'robot_config'), glob('*.config.json'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kaijunge',
    maintainer_email='kaijunge@epfl.ch',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'adapt_hand_driver_node = adapt_hand_driver.adapt_hand_driver_node:main',
            'motor_calibration_node = adapt_hand_driver.motor_calibration_node:main',
            'spring_compensation_node = adapt_hand_driver.spring_compensation_node:main',
            'spring_calibration_node = adapt_hand_driver.spring_calibration_node:main',
            'spring_readout_node = adapt_hand_driver.spring_readout_node:main',
            'tactile_readout_node = adapt_hand_driver.tactile_readout_node:main'
	],
    },
)
