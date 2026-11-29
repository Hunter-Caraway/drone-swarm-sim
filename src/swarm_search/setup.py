from setuptools import find_packages, setup

package_name = "swarm_search"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="swarm",
    maintainer_email="dev@example.invalid",
    description="Frontier-based multi-robot exploration and occupancy-grid mapping.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "mapping_node = swarm_search.mapping_node:main",
            "explore_node = swarm_search.explore_node:main",
            "web_viewer = swarm_search.web_viewer:main",
            "odom_sim_node = swarm_search.odom_sim_node:main",
            "slam_node = swarm_search.slam_node:main",
            "slam_eval_node = swarm_search.slam_eval_node:main",
        ],
    },
)
