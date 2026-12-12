from setuptools import find_packages, setup

package_name = 'krazy8_sim'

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
    description='Sim-only nodes of the Crazyflie swarm mission (the scenario publisher, the pose publisher and the requirements checker).',
    license='Apache-2.0',
    entry_points={'console_scripts': ['scenario_node = krazy8_sim.scenario_node:main',
                                  'sim_pose_node = krazy8_sim.sim_pose_node:main',
                                  'requirements_checker = krazy8_sim.requirements_checker:main']},
)
