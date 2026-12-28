import atexit
import os
from pathlib import Path
import shutil
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher


def start_world(context):
    share = get_package_share_directory("cube_relay")
    world = LaunchConfiguration("world").perform(context) or f"{share}/worlds/cube_relay.wbt"
    port = LaunchConfiguration("port").perform(context)
    mode = LaunchConfiguration("mode").perform(context)
    stage = LaunchConfiguration("stage").perform(context)
    observe = stage == "arm" or (
        stage in ("one", "relay", "bonus") and LaunchConfiguration("observe").perform(context) == "true"
    )
    source = Path(world)
    # The source world can be opened directly in Webots. Use external controllers in this launch only.
    scene = source.read_text()
    local_binding = 'controller "cube_relay_controller"'
    if observe or local_binding in scene:
        scene = scene.replace(local_binding, 'controller "<extern>"')
        if observe:
            scene += '\nRobot { name "relay_observer" supervisor TRUE controller "<extern>" }\n'
        directory = tempfile.TemporaryDirectory(prefix="cube-relay-launch-")
        atexit.register(directory.cleanup)
        world = Path(directory.name) / source.name
        world.write_text(scene)
        view = source.with_name(f".{source.stem}.wbproj")
        if view.is_file():
            shutil.copyfile(view, world.with_name(view.name))
    webots = WebotsLauncher(world=str(world), gui=LaunchConfiguration("gui"), mode=mode, port=port)
    robots = [
        WebotsController(
            robot_name=name,
            namespace=name,
            port=port,
            parameters=[{"robot_description": f"{share}/driver.urdf"}],
        )
        for name in ("robot_1", "robot_2")
    ]
    if observe:
        observer_model = "observer.urdf" if stage == "arm" else "relay_observer.urdf"
        robots.append(WebotsController(
            robot_name="relay_observer",
            port=port,
            parameters=[{"robot_description": f"{share}/{observer_model}"}],
        ))
    return [
        # A terminal inside a different Snap must still use the same sockets as the driver.
        SetEnvironmentVariable("WEBOTS_TMPDIR", os.getenv("WEBOTS_TMPDIR") or tempfile.gettempdir()),
        SetEnvironmentVariable("CUBE_RELAY_STAGE", LaunchConfiguration("stage")),
        SetEnvironmentVariable("CUBE_RELAY_CARGO", LaunchConfiguration("cargo")),
        webots,
        *robots,
        RegisterEventHandler(OnProcessExit(target_action=webots, on_exit=[EmitEvent(event=Shutdown())])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=""),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("mode", default_value="realtime"),
        DeclareLaunchArgument("port", default_value="1234"),
        DeclareLaunchArgument("observe", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("cargo", default_value="plate", choices=["plate", "split"]),
        DeclareLaunchArgument(
            "stage", default_value="relay", choices=["devices", "motion", "arm", "vision", "one", "relay", "bonus"]
        ),
        OpaqueFunction(function=start_world),
    ])
