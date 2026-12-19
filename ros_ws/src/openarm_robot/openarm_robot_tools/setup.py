from setuptools import find_packages, setup

package_name = 'openarm_robot_tools'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/scripts', [
            'scripts/orchestrator.py', 'scripts/cartesian.py', 'scripts/pose_tuner.py', 'scripts/save_pose.py',
            'scripts/go_pose_forward.py', 'scripts/reset_cycle.py', 'scripts/offline_eval.py', 'scripts/first_frames.sh']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='team',
    maintainer_email='todo@todo.com',
    description='옆: robot_cli, 자세 저장·조정, Cartesian, 단독 orchestrator 스크립트',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'robot_cli = openarm_robot_tools.robot_cli:main',
            'task_runner = openarm_robot_tools.task_runner:main',
        ],
    },
)
