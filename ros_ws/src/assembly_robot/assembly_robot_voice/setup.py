import glob

from setuptools import find_packages, setup

package_name = 'assembly_robot_voice'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob.glob('launch/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='team',
    maintainer_email='todo@todo.com',
    description='조립 셀 안내 음성 (announcer_node → /robot/say → tts_node)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'announcer_node = assembly_robot_voice.announcer_node:main',
            'tts_node = assembly_robot_voice.tts_node:main',
        ],
    },
)
