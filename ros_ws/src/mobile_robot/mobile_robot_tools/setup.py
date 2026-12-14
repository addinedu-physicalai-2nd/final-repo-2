from glob import glob

from setuptools import setup

package_name = 'mobile_robot_tools'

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
    description='Operator tools: robot command, event console, handover recorder',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'robot = mobile_robot_tools.robot_cli:main',
            'event_console = mobile_robot_tools.event_console:main',
            'handover_recorder = mobile_robot_tools.handover_recorder:main',
        ],
    },
)
