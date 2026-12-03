from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_prefix, get_package_share_directory
import os

launch_args = [
    DeclareLaunchArgument(name="namespace", default_value="ov_msckf", description="namespace"),
    DeclareLaunchArgument(
        name="ov_enable", default_value="true", description="enable OpenVINS simulation node"
    ),
    DeclareLaunchArgument(
        name="rviz_enable", default_value="false", description="enable rviz2 node"
    ),
    DeclareLaunchArgument(
        name="config",
        default_value="rpng_sim",
        description="config folder name under ov_msckf/config (rpng_sim, euroc_mav, ...)",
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
    DeclareLaunchArgument(name="seed", default_value="5", description="simulation measurement/perturbation seed"),
    DeclareLaunchArgument(name="fej", default_value="true", description="use first-estimate Jacobians"),
    DeclareLaunchArgument(
        name="feat_rep",
        default_value="GLOBAL_3D",
        description="feature representation for msckf/slam/aruco",
    ),
    DeclareLaunchArgument(name="num_clones", default_value="11", description="sliding window clone size"),
    DeclareLaunchArgument(name="num_slam", default_value="50", description="max number of SLAM features"),
    DeclareLaunchArgument(name="num_pts", default_value="100", description="features per camera to track"),
    DeclareLaunchArgument(
        name="max_cameras", default_value="2", description="1 = mono, 2 = stereo, >2 = binocular"
    ),
    DeclareLaunchArgument(
        name="use_stereo", default_value="true", description="track stereo constraints between pairs"
    ),
    DeclareLaunchArgument(name="feat_dist_min", default_value="5.0", description="min generated feature distance"),
    DeclareLaunchArgument(name="feat_dist_max", default_value="7.0", description="max generated feature distance"),
    DeclareLaunchArgument(name="freq_cam", default_value="10.0", description="simulated camera rate [hz]"),
    DeclareLaunchArgument(name="freq_imu", default_value="400.0", description="simulated IMU rate [hz]"),
    DeclareLaunchArgument(
        name="dataset",
        default_value="tum_corridor1_512_16_okvis.txt",
        description="trajectory file name under ov_data/sim",
    ),
    DeclareLaunchArgument(
        name="sim_traj_path",
        default_value="",
        description="explicit absolute path to the groundtruth trajectory (overrides 'dataset')",
    ),
    DeclareLaunchArgument(
        name="sim_do_perturbation", default_value="true", description="perturb the initial state"
    ),
    DeclareLaunchArgument(
        name="sim_do_calibration", default_value="true", description="calibrate camera extr/intr/timeoffset"
    ),
    DeclareLaunchArgument(
        name="sim_do_calib_imu_intrinsics",
        default_value="true",
        description="calibrate IMU rotation/skew-scale intrinsics",
    ),
    DeclareLaunchArgument(
        name="sim_do_calib_g_sensitivity",
        default_value="true",
        description="calibrate gyroscope gravity sensitivity",
    ),
    DeclareLaunchArgument(
        name="dosave_state", default_value="false", description="save total state/covariance/groundtruth"
    ),
    DeclareLaunchArgument(name="path_state_est", default_value="/tmp/ov_estimate.txt", description="total state estimate output"),
    DeclareLaunchArgument(name="path_state_std", default_value="/tmp/ov_estimate_std.txt", description="total state std output"),
    DeclareLaunchArgument(name="path_state_gt", default_value="/tmp/ov_groundtruth.txt", description="total state groundtruth output"),
]


def _resolve_traj_path(dataset, explicit):
    if explicit:
        return explicit

    candidates = []
    try:
        candidates.append(os.path.join(get_package_share_directory("ov_data"), "sim", dataset))
    except Exception:
        pass
    try:
        prefix = get_package_prefix("ov_msckf")
        candidates.append(
            os.path.abspath(os.path.join(prefix, "..", "..", "src", "open_vins", "ov_data", "sim", dataset))
        )
    except Exception:
        pass
    candidates.append(os.path.abspath(os.path.join(os.getcwd(), "src", "open_vins", "ov_data", "sim", dataset)))

    for candidate in candidates:
        if os.path.isfile(candidate):
            return candidate
    return ""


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

    actions = []
    traj_path = _resolve_traj_path(
        LaunchConfiguration("dataset").perform(context),
        LaunchConfiguration("sim_traj_path").perform(context),
    )

    parameters = [
        {"verbosity": LaunchConfiguration("verbosity")},
        {"config_path": config_path},
        {"num_opencv_threads": 0},
        {"use_fej": LaunchConfiguration("fej")},
        {"calib_cam_extrinsics": LaunchConfiguration("sim_do_calibration")},
        {"calib_cam_intrinsics": LaunchConfiguration("sim_do_calibration")},
        {"calib_cam_timeoffset": LaunchConfiguration("sim_do_calibration")},
        {"calib_imu_intrinsics": LaunchConfiguration("sim_do_calib_imu_intrinsics")},
        {"calib_imu_g_sensitivity": LaunchConfiguration("sim_do_calib_g_sensitivity")},
        {"max_clones": LaunchConfiguration("num_clones")},
        {"max_slam": LaunchConfiguration("num_slam")},
        {"use_stereo": LaunchConfiguration("use_stereo")},
        {"max_cameras": LaunchConfiguration("max_cameras")},
        {"feat_rep_msckf": LaunchConfiguration("feat_rep")},
        {"feat_rep_slam": LaunchConfiguration("feat_rep")},
        {"feat_rep_aruco": LaunchConfiguration("feat_rep")},
        {"num_pts": LaunchConfiguration("num_pts")},
        {"sim_seed_state_init": 0},
        {"sim_seed_measurements": LaunchConfiguration("seed")},
        {"sim_seed_preturb": LaunchConfiguration("seed")},
        {"sim_freq_cam": LaunchConfiguration("freq_cam")},
        {"sim_freq_imu": LaunchConfiguration("freq_imu")},
        {"sim_do_perturbation": LaunchConfiguration("sim_do_perturbation")},
        {"sim_min_feature_gen_dist": LaunchConfiguration("feat_dist_min")},
        {"sim_max_feature_gen_dist": LaunchConfiguration("feat_dist_max")},
        {"save_total_state": LaunchConfiguration("dosave_state")},
        {"filepath_est": LaunchConfiguration("path_state_est")},
        {"filepath_std": LaunchConfiguration("path_state_std")},
        {"filepath_gt": LaunchConfiguration("path_state_gt")},
    ]

    if traj_path:
        parameters.append({"sim_traj_path": traj_path})
    else:
        actions.append(
            LogInfo(
                msg="WARN: could not resolve a trajectory file for '{}'; using sim_traj_path from the config".format(
                    LaunchConfiguration("dataset").perform(context)
                )
            )
        )

    node1 = Node(
        package="ov_msckf",
        executable="run_simulation",
        condition=IfCondition(LaunchConfiguration("ov_enable")),
        namespace=LaunchConfiguration("namespace"),
        output="screen",
        parameters=parameters,
    )

    node2 = Node(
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

    actions.append(node1)
    actions.append(node2)
    return actions


def generate_launch_description():
    opfunc = OpaqueFunction(function=launch_setup)
    ld = LaunchDescription(launch_args)
    ld.add_action(opfunc)
    return ld
