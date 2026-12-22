from glob import glob

from setuptools import setup

package_name = "sim_bringup"

setup(
    name=package_name,
    version="0.5.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/sim_bringup"]),
        ("share/sim_bringup", ["package.xml"]),
        ("share/sim_bringup/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": [
        "startup = sim_bringup.startup:main",
        "sensor_relay = sim_bringup.sensor_relay:main",
        "contact_monitor = sim_bringup.contact_monitor:main",
        "vicon_relay = sim_bringup.vicon_relay:main",
        "flight_report = sim_bringup.flight_report:main",
        "feature_supervisor = sim_bringup.feature_supervisor:main",
    ]},
)
