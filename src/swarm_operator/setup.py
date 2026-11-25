from setuptools import setup

package_name = 'swarm_operator'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/p0_manual.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='swarm',
    maintainer_email='dev@example.invalid',
    description='Operator command gateway',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'operator_gateway = swarm_operator.gateway_node:main',
        'velocity_shaper = swarm_operator.shaper_node:main',
        'gamepad_mapper = swarm_operator.mapper_node:main',
    ]},
)
