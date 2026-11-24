from setuptools import find_packages, setup

setup(
    name="swarm_px4_adapter",
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[("share/ament_index/resource_index/packages", ["resource/swarm_px4_adapter"]),
                ("share/swarm_px4_adapter", ["package.xml"])],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["adapter_node = swarm_px4_adapter.adapter_node:main"]},
)
