from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

launch_args = [
    DeclareLaunchArgument(name="namespace", default_value="ov_msckf", description="namespace"),
    DeclareLaunchArgument(
        name="ov_enable", default_value="true", description="enable OpenVINS estimator node"
    ),
    DeclareLaunchArgument(
        name="camera_driver_enable",
        default_value="true",
        description="launch the v4l2_camera driver (disable if you publish images yourself)",
    ),
    DeclareLaunchArgument(
        name="rviz_enable", default_value="false", description="enable rviz2 node"
    ),
    DeclareLaunchArgument(
        name="config",
        default_value="mono_camera",
        description="config folder name under ov_msckf/config (must be monocular, only cam0)",
    ),
    DeclareLaunchArgument(
        name="config_path",
        default_value="",
        description="path to estimator_config.yaml. If not given, determined from 'config'",
    ),
    DeclareLaunchArgument(
        name="verbosity",
        default_value="INFO",
        description="ALL, DEBUG, INFO, WARNING, ERROR, SILENT",
    ),
    DeclareLaunchArgument(
        name="save_total_state",
        default_value="false",
        description="record the total state with calibration and features to a txt file",
    ),
    DeclareLaunchArgument(
        name="video_device", default_value="/dev/video0", description="v4l2 camera device"
    ),
    DeclareLaunchArgument(name="image_width", default_value="848", description="capture width"),
    DeclareLaunchArgument(name="image_height", default_value="480", description="capture height"),
    DeclareLaunchArgument(
        name="pixel_format", default_value="GREY", description="v4l2 fourcc, e.g. GREY or YUYV"
    ),
    DeclareLaunchArgument(
        name="output_encoding", default_value="mono8", description="ROS image encoding to publish"
    ),
    DeclareLaunchArgument(
        name="camera_topic", default_value="/cam0/image_raw", description="mono image topic"
    ),
    DeclareLaunchArgument(name="imu_topic", default_value="/imu0", description="IMU topic"),
    DeclareLaunchArgument(
        name="camera_info_url", default_value="", description="optional camera_info yaml url"
    ),
]


def launch_setup(context):
    config_path = LaunchConfiguration("config_path").perform(context)
    if not config_path:
        configs_dir = os.path.join(get_package_share_directory("ov_msckf"), "config")
        available_configs = os.listdir(configs_dir)
        config = LaunchConfiguration("config").perform(context)
        if config in available_configs:
            config_path = os.path.join(configs_dir, config, "estimator_config.yaml")
        else:
            return [
                LogInfo(
                    msg="ERROR: unknown config: '{}' - Available configs are: {} - not starting OpenVINS".format(
                        config, ", ".join(available_configs)
                    )
                )
            ]
    else:
        if not os.path.isfile(config_path):
            return [
                LogInfo(
                    msg="ERROR: config_path file: '{}' - does not exist. - not starting OpenVINS".format(config_path)
                )
            ]

    camera_topic = LaunchConfiguration("camera_topic").perform(context)
    imu_topic = LaunchConfiguration("imu_topic").perform(context)
    image_width = int(LaunchConfiguration("image_width").perform(context))
    image_height = int(LaunchConfiguration("image_height").perform(context))

    camera_node = Node(
        package="v4l2_camera",
        executable="v4l2_camera_node",
        condition=IfCondition(LaunchConfiguration("camera_driver_enable")),
        output="screen",
        parameters=[
            {"video_device": LaunchConfiguration("video_device").perform(context)},
            {"image_size": [image_width, image_height]},
            {"pixel_format": LaunchConfiguration("pixel_format").perform(context)},
            {"output_encoding": LaunchConfiguration("output_encoding").perform(context)},
            {"camera_info_url": LaunchConfiguration("camera_info_url").perform(context)},
        ],
        remappings=[("image_raw", camera_topic)],
    )

    ov_node = Node(
        package="ov_msckf",
        executable="run_subscribe_msckf",
        condition=IfCondition(LaunchConfiguration("ov_enable")),
        namespace=LaunchConfiguration("namespace"),
        output="screen",
        parameters=[
            {"verbosity": LaunchConfiguration("verbosity")},
            {"config_path": config_path},
            {"max_cameras": 1},
            {"use_stereo": False},
            {"save_total_state": LaunchConfiguration("save_total_state")},
            {"cam0_rostopic": camera_topic},
            {"imu0_rostopic": imu_topic},
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        condition=IfCondition(LaunchConfiguration("rviz_enable")),
        arguments=[
            "-d" + os.path.join(get_package_share_directory("ov_msckf"), "launch", "display_openvins.rviz"),
            "--ros-args",
            "--log-level",
            "warn",
        ],
    )

    return [camera_node, ov_node, rviz_node]


def generate_launch_description():
    opfunc = OpaqueFunction(function=launch_setup)
    ld = LaunchDescription(launch_args)
    ld.add_action(opfunc)
    return ld
