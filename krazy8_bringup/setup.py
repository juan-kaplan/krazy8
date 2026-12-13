from glob import glob

from setuptools import setup

package_name = 'krazy8_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/scenarios', glob('config/scenarios/*.yaml')),
        ('share/' + package_name + '/config/sim', glob('config/sim/*.yaml')),
        ('share/' + package_name + '/config/lab.example', glob('config/lab.example/*.yaml')),
        ('share/' + package_name + '/config/rviz', glob('config/rviz/*.rviz')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='juan-kaplan',
    maintainer_email='jkaplan@udesa.edu.ar',
    description='Launch files and configs of the Crazyflie swarm mission.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['goal_node = krazy8_bringup.goal_node:main',
                                    'goal_click_node = krazy8_bringup.goal_click_node:main',
                                    'window_relay = krazy8_bringup.window_relay:main']},
)
