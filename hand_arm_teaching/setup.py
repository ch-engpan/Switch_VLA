from setuptools import setup

package_name = 'hand_arm_teaching'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    py_modules=[
        'hand_arm_teaching.playback_functions',
        'hand_arm_teaching.teaching_functions'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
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
            'teaching_node = hand_arm_teaching.teaching_node:main',
            'playback_node = hand_arm_teaching.playback_node:main',
            'toggle_stiffness_node = hand_arm_teaching.toggle_stiffness_node:main',
            'hand_teaching_node = hand_arm_teaching.hand_teaching_node:main',
            'hand_playback_node = hand_arm_teaching.hand_playback_node:main',
            'hand_teleop_playback_node = hand_arm_teaching.hand_teleop_playback_node:main'
        ],
    },
)
