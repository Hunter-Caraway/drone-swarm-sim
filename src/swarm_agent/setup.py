from setuptools import setup

package_name = 'swarm_agent'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/p0_patrol.yaml']),
        ('share/' + package_name + '/launch', ['launch/p0_patrol.launch.py', 'launch/p0_demo.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='swarm',
    maintainer_email='dev@example.invalid',
    description='Per-vehicle supervisor and prototype coordinated patrol',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'agent = swarm_agent.agent_node:main',
        'phase_relay = swarm_agent.relay_node:main',
    ]},
)
