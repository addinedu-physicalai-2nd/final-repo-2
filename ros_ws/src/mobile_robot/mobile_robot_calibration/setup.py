from glob import glob

from setuptools import setup

package_name = 'mobile_robot_calibration'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='JunYeoby',
    description='Calibration and measurement tools (give_setup, give_sweep, reach_measure, pull_probe)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'give_setup = mobile_robot_calibration.give_setup:main',
            'give_sweep = mobile_robot_calibration.give_sweep:main',
            'reach_measure = mobile_robot_calibration.reach_measure:main',
            'pull_probe = mobile_robot_calibration.pull_probe:main',
        ],
    },
)
