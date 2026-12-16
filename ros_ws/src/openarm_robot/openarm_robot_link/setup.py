from setuptools import find_packages, setup

package_name = 'openarm_robot_link'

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
    description='① 입구층: main_service TaskCommand → LoadTool action, TaskEvent·ModuleState 보고',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'link_node = openarm_robot_link.link_node:main',
        ],
    },
)
