from glob import glob
from setuptools import setup

package_name = 'mobile_robot_voice'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='JunYeoby',
    description='Voice commands for Vic Pinky',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'stt_test = mobile_robot_voice.stt_core:main',
            'stt_node = mobile_robot_voice.stt_node:main',
            'tts_node = mobile_robot_voice.tts_node:main',
            'command_node = mobile_robot_voice.command_node:main',
        ],
    },
)
