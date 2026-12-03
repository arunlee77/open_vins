from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

launch_args = [
    DeclareLaunchArgument(
        name="namespace", default_value="ov_msckf", description="OpenVINS node namespace"
    ),
    DeclareLaunchArgument(
        name="ov_enable", default_value="true", description="enable OpenVINS estimator node"
    ),
    DeclareLaunchArgument(
        name="driver_enable",
        default_value="true",
        description="launch the realsense2_camera driver (disable if you already publish the topics)",
    ),
    DeclareLaunchArgument(
        name="rviz_enable", default_value="false", description="enable rviz2 node"
    ),
    DeclareLaunchArgument(
        name="config",
        default_value="rs_d455",
        description="monocular config folder under ov_msckf/config (only cam0). rs_d455 is calibrated for D455 color 848x480",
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
        name="camera_namespace",
        default_value="d455",
        description="realsense camera_name / topic prefix; topics become /<ns>/color/image_raw and /<ns>/imu",
    ),
    DeclareLaunchArgument(
        name="camera_stream",
        default_value="color",
        description="'color' (matches the rs_d455 calibration) or 'infra1' (real mono IR; needs IR calibration!)",
    ),
    DeclareLaunchArgument(
        name="color_profile",
        default_value="848x480x30",
        description="realsense color profile WxHxFPS; must match the estimator calibration (rs_d455 = 848x480)",
    ),
    DeclareLaunchArgument(
        name="unite_imu_method",
        default_value="2",
        description="realsense IMU fusion method: 2 = linear interpolation (some versions expect 'linear_interpolation')",
    ),
    DeclareLaunchArgument(
        name="gyro_fps",
        default_value="400",
        description="gyro rate; should match imu0 update_rate in the Kalibr IMU chain (rs_d455 = 400)",
    ),
    DeclareLaunchArgument(
        name="accel_fps",
        default_value="250",
        description="accel rate; D455 supports 63/250",
    ),
]


def _is_true(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ("1", "true", "yes", "on")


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

    camera_namespace = LaunchConfiguration("camera_namespace").perform(context)
    camera_stream = LaunchConfiguration("camera_stream").perform(context).strip().lower()
    if camera_stream not in ("color", "infra1"):
        return [
            LogInfo(
                msg="ERROR: camera_stream must be 'color' or 'infra1', got '{}' - not starting OpenVINS".format(
                    camera_stream
                )
            )
        ]

    if camera_stream == "infra1":
        camera_topic = "/{}/infra1/image_rect_raw".format(camera_namespace)
    else:
        camera_topic = "/{}/color/image_raw".format(camera_namespace)
    imu_topic = "/{}/imu".format(camera_namespace)

    actions = []

    if _is_true(context, "driver_enable"):
        try:
            rs_share = get_package_share_directory("realsense2_camera")
        except Exception:
            return [
                LogInfo(
                    msg="ERROR: package 'realsense2_camera' not found - install it first "
                    "('sudo apt install ros-humble-realsense2-camera') or set driver_enable:=false"
                )
            ]

        if camera_stream == "infra1":
            actions.append(
                LogInfo(
                    msg="WARNING: camera_stream:=infra1 uses the IR camera - 'config:=rs_d455' is a COLOR "
                    "calibration and will give wrong results. Calibrate the IR camera and use a matching config."
                )
            )

        driver = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(rs_share, "launch", "rs_launch.py")),
            launch_arguments=[
                ("camera_namespace", ""),
                ("camera_name", camera_namespace),
                ("enable_color", "true" if camera_stream == "color" else "false"),
                ("enable_depth", "false"),
                ("enable_infra1", "true" if camera_stream == "infra1" else "false"),
                ("enable_infra2", "false"),
                ("enable_gyro", "true"),
                ("enable_accel", "true"),
                ("gyro_fps", LaunchConfiguration("gyro_fps").perform(context)),
                ("accel_fps", LaunchConfiguration("accel_fps").perform(context)),
                ("unite_imu_method", LaunchConfiguration("unite_imu_method").perform(context)),
                ("rgb_camera.color_profile", LaunchConfiguration("color_profile").perform(context)),
                ("pointcloud.enable", "false"),
            ],
        )
        actions.append(driver)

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
            {"calib_cam_extrinsics": False},
            {"calib_cam_intrinsics": False},
            {"calib_cam_timeoffset": False},
            {"try_zupt": True},
            {"save_total_state": LaunchConfiguration("save_total_state")},
            {"cam0_rostopic": camera_topic},
            {"imu0_rostopic": imu_topic},
        ],
    )
    actions.append(ov_node)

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
    actions.append(rviz_node)

    return actions


def generate_launch_description():
    opfunc = OpaqueFunction(function=launch_setup)
    ld = LaunchDescription(launch_args)
    ld.add_action(opfunc)
    return ld
