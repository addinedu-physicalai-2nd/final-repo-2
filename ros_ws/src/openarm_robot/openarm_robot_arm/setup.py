from setuptools import find_packages, setup

package_name = 'openarm_robot_arm'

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
    description='③ 기술층: 저장 자세 이동·Cartesian·붓기·그리퍼·컨트롤러 전환 (ArmMove action 서버)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'arm_node = openarm_robot_arm.arm_node:main',
        ],
    },
)
