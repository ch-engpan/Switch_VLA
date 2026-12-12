from setuptools import setup

package_name = 'dynamixel_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='your_email@example.com',
    description='ROS2 package for controlling Dynamixel XL330 motors and getting feedback',
    license='Your License',
    entry_points={
        'console_scripts': [
            'feedback_node = dynamixel_control.feedback_node:main',
            'command_node = dynamixel_control.command_node:main',
            'combined_node = dynamixel_control.combined_node:main',  # Add this line
        ],
    },
)
