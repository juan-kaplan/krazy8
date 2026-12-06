from glob import glob

from setuptools import find_packages, setup

package_name = 'crazy8_core'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='juan-kaplan',
    maintainer_email='jkaplan@udesa.edu.ar',
    description='Mission planning for the Crazyflie swarm: trajectory plan and rule checks, no ROS.',
    license='Apache-2.0',
    entry_points={'console_scripts': []},
)
