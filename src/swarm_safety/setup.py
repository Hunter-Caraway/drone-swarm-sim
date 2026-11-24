from setuptools import setup

package_name = 'swarm_safety'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/safety_chain.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='swarm',
    maintainer_email='dev@example.invalid',
    description='Command arbiter + safety gate',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'command_arbiter = swarm_safety.arbiter_node:main',
        'safety_gate = swarm_safety.gate_node:main',
    ]},
)
