from setuptools import find_packages, setup

package_name = 'openarm_robot_policy'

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
    description='③ 기술층: 왼팔 ACT 정책 실행 (PolicyRun action 서버). 추론은 교안 openarm_lerobot policy 를 LeRobot 가상환경에서 실행',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'policy_node = openarm_robot_policy.policy_node:main',
        ],
    },
)
