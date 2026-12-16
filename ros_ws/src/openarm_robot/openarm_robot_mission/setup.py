from setuptools import find_packages, setup

package_name = 'openarm_robot_mission'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='team',
    maintainer_email='todo@todo.com',
    description='② 임무층: 공구 적재 1~8단계 상태머신 (LoadTool action 서버)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mission_node = openarm_robot_mission.mission_node:main',
        ],
    },
)
