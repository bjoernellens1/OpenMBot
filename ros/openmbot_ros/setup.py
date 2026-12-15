from setuptools import setup


setup(
    name="openmbot_ros",
    version="0.0.1",
    packages=["openmbot_ros"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/openmbot_ros"]),
        ("share/openmbot_ros", ["package.xml"]),
        ("share/openmbot_ros/launch", ["launch/sim.launch.py", "launch/twin.launch.py"]),
        ("share/openmbot_ros/rviz", ["rviz/sim.rviz", "rviz/twin.rviz"]),
        ("share/openmbot_ros", ["frames.json"]),
        ("share/openmbot_ros/urdf", ["urdf/mbot2.urdf.xacro", "urdf/mbot2_simple.urdf"]),
        ("share/openmbot_ros/meshes", [
            "meshes/mbot2_body.glb", "meshes/mbot2_wheel.glb",
            "meshes/mbot2_body.dae", "meshes/mbot2_wheel.dae"]),
    ],
    install_requires=["setuptools"],
    entry_points={
        "console_scripts": [
            "bridge = openmbot_ros.bridge:main",
            "robot_bridge = openmbot_ros.robot_bridge:main",
            "stock_reader = openmbot_ros.stock:main",
            "native_reader = openmbot_ros.native:main",
        ],
    },
)
