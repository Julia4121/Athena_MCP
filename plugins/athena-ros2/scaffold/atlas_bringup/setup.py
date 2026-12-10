from setuptools import find_packages, setup

package_name = "atlas_bringup"
setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/atlas_bringup"]),
        ("share/atlas_bringup", ["package.xml"]),
        ("share/atlas_bringup/launch", ["launch/atlas_bringup.launch.py"]),
        ("share/atlas_bringup/config", ["config/scenario_manifest.json"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Julia",
    maintainer_email="julia@example.com",
    description="Supervised real-drone scenario bringup and runner",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "atlas-scenario-runner = atlas_bringup.scenario_runner:main",
        "atlas_dashboard_bridge = atlas_bringup.dashboard_bridge:main",
    ]},
)
