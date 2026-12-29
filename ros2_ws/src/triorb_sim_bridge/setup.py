from glob import glob
from setuptools import setup

package_name = "triorb_sim_bridge"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "api_emulator = triorb_sim_bridge.api_emulator:main",
            "isaac_link = triorb_sim_bridge.isaac_link:main",
            "a_method_mission = triorb_sim_bridge.a_method_mission:main",
        ],
    },
)
