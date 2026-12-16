from setuptools import find_packages, setup

package_name = 'openarm_robot_perception'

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
    description='③ 기술층: 외부 top 캠 영상 (공구 확인은 TODO)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'perception_node = openarm_robot_perception.perception_node:main',
        ],
    },
)
