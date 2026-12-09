from setuptools import find_packages, setup

package_name = 'assembly_robot_policy'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/scripts', ['scripts/omx_policy_server.py', 'scripts/omx_insert_train.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='team',
    maintainer_email='todo@todo.com',
    description='③ 기술층: ACT 추론 (PolicyRun action 서버)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'policy_node = assembly_robot_policy.policy_node:main',
        ],
    },
)
