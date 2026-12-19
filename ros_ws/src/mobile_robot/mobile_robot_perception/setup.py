from glob import glob

from setuptools import setup

package_name = 'mobile_robot_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.xml')),
        ('share/' + package_name + '/models', glob('models/*.pt')),   # YOLO-pose 한 벌 (12-17: 저장소에 3벌 있던 것 정리)
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='JunYeoby',
    description='Raised-hand person detection for Vic Pinky',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'hand_raise_demo = mobile_robot_perception.hand_raise_demo:main',
            'raised_hand_node = mobile_robot_perception.raised_hand_node:main',
        ],
    },
)
