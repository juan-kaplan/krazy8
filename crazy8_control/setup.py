from setuptools import find_packages, setup

package_name = 'crazy8_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='juan-kaplan',
    maintainer_email='jkaplan@udesa.edu.ar',
    description='Flight nodes of the Crazyflie swarm mission (for now: the planner service).',
    license='Apache-2.0',
    entry_points={'console_scripts': ['planner_node = crazy8_control.planner_node:main']},
)
