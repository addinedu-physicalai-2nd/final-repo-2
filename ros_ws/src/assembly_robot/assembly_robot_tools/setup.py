import glob

from setuptools import find_packages, setup

package_name = 'assembly_robot_tools'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/scripts', glob.glob('scripts/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='team',
    maintainer_email='todo@todo.com',
    description='옆: 시연 녹화(lerobot-record 래퍼), CLI, 이벤트 콘솔',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'robot_cli = assembly_robot_tools.robot_cli:main',
        ],
    },
)
