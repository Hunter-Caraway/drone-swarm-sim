import glob
from setuptools import find_packages, setup

setup(
    name="swarm_bringup",
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[("share/ament_index/resource_index/packages", ["resource/swarm_bringup"]),
                ("share/swarm_bringup", ["package.xml"]),
                ("share/swarm_bringup/launch", glob.glob("launch/*.py"))],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["wp04_acceptance = swarm_bringup.wp04_acceptance:main",
                                      "check_manifest = swarm_bringup.manifest:main"]},
)
