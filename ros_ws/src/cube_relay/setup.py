from setuptools import setup


setup(
    name="cube_relay",
    version="0.1.0",
    packages=["cube_relay"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/cube_relay"]),
        ("share/cube_relay", [
            "package.xml", "resource/driver.urdf", "resource/observer.urdf", "resource/relay_observer.urdf",
        ]),
        ("share/cube_relay/launch", ["launch/relay.launch.py"]),
        (
            "share/cube_relay/worlds",
            ["../../../worlds/cube_relay.wbt", "../../../worlds/.cube_relay.wbproj", "../../../worlds/pair_tray.wbt.inc"],
        ),
    ],
)
