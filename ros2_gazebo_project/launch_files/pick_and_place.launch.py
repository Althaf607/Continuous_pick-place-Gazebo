"""
Unified launch file for the UR5e continuous pick and place system.
Uses event-driven sequencing to handle variable Gazebo startup times.

ARCHITECTURE NOTES:
  - robot_description (URDF) and robot_description_semantic (SRDF) are both
    expanded eagerly via subprocess at launch-generation time.
  - Both are wrapped with ParameterValue(value, value_type=str) to bypass
    the ROS 2 Humble YAML-parsing crash that the upstream ur_moveit.launch.py
    triggers on robot_description_semantic.
  - MoveIt is launched INLINE (not via IncludeLaunchDescription) so we have
    full control over parameter wrapping.
  - RSP loads the URDF from a temp YAML file on disk, not via CLI injection,
    to stay under the rcl argument buffer limit.
  - XML comments are stripped from expanded URDF/SRDF to cut string size.
  - A rosbag recorder captures all key topics for post-analysis.
"""

import os, re, subprocess, tempfile, yaml
from datetime import datetime
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription, TimerAction,
    SetEnvironmentVariable, RegisterEventHandler,
    ExecuteProcess,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import shutil


def _strip_xml_comments(xml_string: str) -> str:
    """Remove all XML/HTML comments from a string."""
    return re.sub(r'<!--.*?-->', '', xml_string, flags=re.DOTALL)


def _load_yaml(package_name, file_path):
    """Load a YAML file from a ROS 2 package share directory."""
    pkg_path = get_package_share_directory(package_name)
    with open(os.path.join(pkg_path, file_path), 'r') as f:
        return yaml.safe_load(f)


def generate_launch_description():
    pkg_share = get_package_share_directory('ur5_pick_and_place')

    # Copy relaxed controllers to /tmp (avoids XML-escaping of workspace paths)
    _src_ctrl = os.path.join(pkg_share, 'urdf', 'ur_controllers_relaxed.yaml')
    controllers_config = '/tmp/ur_controllers_relaxed.yaml'
    shutil.copy2(_src_ctrl, controllers_config)

    # ─── EAGER XACRO EXPANSION: URDF ───────────────────────────────
    xacro_path = os.path.join(pkg_share, 'urdf', 'ur5e_with_gripper.urdf.xacro')
    try:
        robot_description_xml = subprocess.check_output([
            'xacro', xacro_path,
            'name:=ur', 'ur_type:=ur5e', 'sim_gazebo:=true',
            f'simulation_controllers:={controllers_config}',
        ], stderr=subprocess.STDOUT).decode('utf-8')
    except subprocess.CalledProcessError as e:
        raise RuntimeError(f'URDF xacro failed:\n{e.output.decode()}')
    robot_description_xml = _strip_xml_comments(robot_description_xml)

    # ─── EAGER XACRO EXPANSION: SRDF ───────────────────────────────
    srdf_path = os.path.join(pkg_share, 'srdf', 'ur.srdf.xacro')
    try:
        robot_description_semantic_xml = subprocess.check_output([
            'xacro', srdf_path, 'name:=ur', 'prefix:=',
        ], stderr=subprocess.STDOUT).decode('utf-8')
    except subprocess.CalledProcessError as e:
        raise RuntimeError(f'SRDF xacro failed:\n{e.output.decode()}')
    robot_description_semantic_xml = _strip_xml_comments(
        robot_description_semantic_xml
    )

    # ─── RSP PARAMETER FILE (disk-based, bypasses CLI buffer limit) ─
    rsp_params = {
        'robot_state_publisher': {
            'ros__parameters': {
                'use_sim_time': True,
                'robot_description': robot_description_xml,
            }
        }
    }
    rsp_yaml = tempfile.NamedTemporaryFile(
        mode='w', prefix='rsp_params_', suffix='.yaml', delete=False
    )
    yaml.dump(rsp_params, rsp_yaml, default_flow_style=False)
    rsp_yaml.close()

    # ─── 1. GAZEBO ──────────────────────────────────────────────────
    gazebo_model_path = SetEnvironmentVariable(
        'GAZEBO_MODEL_PATH',
        os.path.join(pkg_share, 'models') + ':'
        + os.environ.get('GAZEBO_MODEL_PATH', ''),
    )
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('gazebo_ros'),
            'launch', 'gazebo.launch.py',
        )),
        launch_arguments={
            'verbose': 'true',
            'world': os.path.join(pkg_share, 'worlds', 'pick_and_place.world'),
        }.items(),
    )

    # ─── 2. ROBOT STATE PUBLISHER + SPAWN ───────────────────────────
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[rsp_yaml.name],
    )
    spawn_ur = Node(
        package='gazebo_ros', executable='spawn_entity.py',
        arguments=['-entity', 'ur', '-topic', '/robot_description',
                   '-spawn_service_timeout', '120.0'],
        output='screen',
    )
    joint_state_broadcaster = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster',
                   '--controller-manager-timeout', '120'],
        output='screen',
    )
    joint_trajectory_controller = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_trajectory_controller',
                   '--controller-manager-timeout', '120'],
        output='screen',
    )

    # ─── 3. MoveIt 2 (INLINED) ─────────────────────────────────────
    # Properly wrapped parameters — fixes the Humble YAML-parsing crash
    robot_desc = {
        'robot_description': ParameterValue(
            robot_description_xml, value_type=str
        ),
    }
    robot_desc_semantic = {
        'robot_description_semantic': ParameterValue(
            robot_description_semantic_xml, value_type=str
        ),
    }

    # Kinematics (loaded as a YAML parameter file)
    kinematics_file = os.path.join(pkg_share, 'config', 'kinematics.yaml')

    # Joint limits for planning
    robot_desc_planning = {
        'robot_description_planning': _load_yaml(
            'ur5_pick_and_place', 'config/joint_limits.yaml'
        ),
    }

    # OMPL planning pipeline
    ompl_cfg = {
        'move_group': {
            'planning_plugin': 'ompl_interface/OMPLPlanner',
            'request_adapters': ' '.join([
                'default_planner_request_adapters/AddTimeOptimalParameterization',
                'default_planner_request_adapters/FixWorkspaceBounds',
                'default_planner_request_adapters/FixStartStateBounds',
                'default_planner_request_adapters/FixStartStateCollision',
                'default_planner_request_adapters/FixStartStatePathConstraints',
            ]),
            'start_state_max_bounds_error': 0.1,
        },
    }
    ompl_yaml = _load_yaml('ur5_pick_and_place', 'config/ompl_planning.yaml')
    ompl_cfg['move_group'].update(ompl_yaml)

    # Trajectory execution
    traj_exec = {
        'moveit_manage_controllers': False,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
        'trajectory_execution.allowed_start_tolerance': 0.01,
        'trajectory_execution.execution_duration_monitoring': False,
    }

    # MoveIt Simple Controller Manager (from upstream, switched for sim)
    moveit_ctrl = _load_yaml('ur_moveit_config', 'config/controllers.yaml')
    if 'scaled_joint_trajectory_controller' in moveit_ctrl:
        moveit_ctrl['scaled_joint_trajectory_controller']['default'] = False
    if 'joint_trajectory_controller' in moveit_ctrl:
        moveit_ctrl['joint_trajectory_controller']['default'] = True
    moveit_controllers = {
        'moveit_simple_controller_manager': moveit_ctrl,
        'moveit_controller_manager':
            'moveit_simple_controller_manager/MoveItSimpleControllerManager',
    }

    planning_scene = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
    }

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            robot_desc, robot_desc_semantic,
            {'publish_robot_description_semantic': True},
            kinematics_file,
            robot_desc_planning, ompl_cfg,
            traj_exec, moveit_controllers, planning_scene,
            {'use_sim_time': True},
        ],
    )

    # RViz (use our config, fall back to upstream)
    rviz_file = os.path.join(pkg_share, 'rviz', 'view_robot.rviz')
    if not os.path.exists(rviz_file):
        rviz_file = os.path.join(
            get_package_share_directory('ur_moveit_config'),
            'rviz', 'view_robot.rviz',
        )
    rviz_node = Node(
        package='rviz2', executable='rviz2', name='rviz2_moveit',
        output='log', arguments=['-d', rviz_file],
        parameters=[
            robot_desc, robot_desc_semantic,
            ompl_cfg, kinematics_file,
            robot_desc_planning, {'use_sim_time': True},
        ],
    )

    # ─── 4. ENVIRONMENT MODELS ──────────────────────────────────────
    models = os.path.join(pkg_share, 'models')
    block_sdf = os.path.join(models, 'block', 'model.sdf')
    table_sdf = os.path.join(models, 'table', 'model.sdf')
    conveyor_sdf = os.path.join(models, 'conveyor', 'model.sdf')

    spawn_table = Node(
        package='gazebo_ros', executable='spawn_entity.py',
        arguments=['-entity', 'table', '-file', table_sdf,
                   '-x', '0.3', '-y', '-0.5', '-z', '0.0',
                   '-spawn_service_timeout', '120.0'],
        output='screen',
    )
    spawn_conveyor = Node(
        package='gazebo_ros', executable='spawn_entity.py',
        arguments=['-entity', 'conveyor', '-file', conveyor_sdf,
                   '-x', '0.0', '-y', '0.5', '-z', '0.0',
                   '-spawn_service_timeout', '120.0'],
        output='screen',
    )
    spawn_block_1 = Node(
        package='gazebo_ros', executable='spawn_entity.py',
        arguments=['-entity', 'block_1', '-file', block_sdf,
                   '-x', '0.50', '-y', '0.5', '-z', '0.79',
                   '-spawn_service_timeout', '120.0'],
        output='screen',
    )
    spawn_block_2 = Node(
        package='gazebo_ros', executable='spawn_entity.py',
        arguments=['-entity', 'block_2', '-file', block_sdf,
                   '-x', '0.30', '-y', '0.5', '-z', '0.79',
                   '-spawn_service_timeout', '120.0'],
        output='screen',
    )
    spawn_block_3 = Node(
        package='gazebo_ros', executable='spawn_entity.py',
        arguments=['-entity', 'block_3', '-file', block_sdf,
                   '-x', '0.10', '-y', '0.5', '-z', '0.79',
                   '-spawn_service_timeout', '120.0'],
        output='screen',
    )

    # ─── 5. PICK AND PLACE NODE ─────────────────────────────────────
    pnp_node = Node(
        package='ur5_pick_and_place',
        executable='pick_and_place_node.py',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # ─── 6. ROSBAG RECORDER ────────────────────────────────────────
    # Records all key topics for post-analysis / viva demonstration.
    # Saved to ~/rosbags/<timestamp>_pick_and_place/
    bag_dir = os.path.expanduser('~/rosbags')
    os.makedirs(bag_dir, exist_ok=True)
    bag_name = datetime.now().strftime('%Y%m%d_%H%M%S') + '_pick_and_place'
    bag_path = os.path.join(bag_dir, bag_name)

    rosbag_record = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'record',
            '-o', bag_path,
            # ── Robot State ──
            '/joint_states',
            '/robot_description',
            '/tf',
            '/tf_static',
            # ── Camera / Vision ──
            '/overhead_cam/image_raw',
            '/overhead_cam/image_annotated',
            '/overhead_cam/camera_info',
            # ── Gripper ──
            '/gripper/switch',
            # ── MoveIt ──
            '/move_action/_action/status',
            '/move_action/_action/feedback',
            '/planning_scene',
            '/display_planned_path',
            # ── Gazebo Entity State ──
            '/gazebo/set_entity_state',
            '/gazebo/get_entity_state',
            # ── Controller Feedback ──
            '/joint_trajectory_controller/state',
        ],
        output='screen',
    )

    # ─── EVENT-DRIVEN SEQUENCING ────────────────────────────────────
    # spawn_ur → JSB → JTC → (MoveIt + table + conveyor + rosbag)
    #                          table → (10s) → pnp_node
    #                          conveyor → (2s) → blocks
    after_spawn_ur = RegisterEventHandler(OnProcessExit(
        target_action=spawn_ur,
        on_exit=[joint_state_broadcaster],
    ))
    after_jsb = RegisterEventHandler(OnProcessExit(
        target_action=joint_state_broadcaster,
        on_exit=[joint_trajectory_controller],
    ))
    after_jtc = RegisterEventHandler(OnProcessExit(
        target_action=joint_trajectory_controller,
        on_exit=[
            spawn_table, spawn_conveyor,
            move_group_node, rviz_node,
            rosbag_record,  # start recording when sim is ready
        ],
    ))
    after_conveyor = RegisterEventHandler(OnProcessExit(
        target_action=spawn_conveyor,
        on_exit=[TimerAction(period=2.0, actions=[
            spawn_block_1, spawn_block_2, spawn_block_3,
        ])],
    ))
    after_table = RegisterEventHandler(OnProcessExit(
        target_action=spawn_table,
        on_exit=[TimerAction(period=10.0, actions=[pnp_node])],
    ))

    return LaunchDescription([
        gazebo_model_path,
        gazebo,
        robot_state_publisher,
        TimerAction(period=3.0, actions=[spawn_ur]),
        after_spawn_ur,
        after_jsb,
        after_jtc,
        after_conveyor,
        after_table,
    ])
