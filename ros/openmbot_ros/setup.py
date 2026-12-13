from setuptools import setup


setup(
    name="openmbot_ros",
    version="0.0.1",
    packages=["openmbot_ros"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/openmbot_ros"]),
        ("share/openmbot_ros", ["package.xml"]),
        ("share/openmbot_ros/launch", ["launch/sim.launch.py"]),
        ("share/openmbot_ros/rviz", ["rviz/sim.rviz"]),
    ],
    install_requires=["setuptools"],
    entry_points={
        "console_scripts": [
            "bridge = openmbot_ros.bridge:main",
            "stock_reader = openmbot_ros.stock:main",
            "native_reader = openmbot_ros.native:main",
        ],
    },
)
