"""The integrated system in ONE launch (build plan Phase 6): simulator + localization + Account 2 + Account 1.

  ros2 launch sewer_bringup full_mission.launch.py                       # headless, clean
  ros2 launch sewer_bringup full_mission.launch.py headless:=false       # with the Gazebo window (demo)
  ros2 launch sewer_bringup full_mission.launch.py headless:=false rviz:=true   # + RViz mission view (live map, markers)
  ros2 launch sewer_bringup full_mission.launch.py speed:=0.35           # the original slow driving speed (default 0.7)
  ros2 launch sewer_bringup full_mission.launch.py demo:=true            # SHORT mission for a live demo (see below)

demo:=true explores only A - J1 - J2 (14 m of the network: two graspable objects, one too heavy, the narrow obstruction B2,
wall defects) instead of the whole 53 m: the same world, robot and code, a mission a few times shorter.
  ros2 launch sewer_bringup full_mission.launch.py disturbed:=true severity:=2.0 odom_disturbed:=true odom_severity:=2.0

Starts, in this order (same sequence and waits as tests/account2_live_check.sh, which was run on the laptop):
  t = 0 s    sewer_manipulation/inspection_sim.launch.py   Gazebo inspection world + inspection robot (arm, gripper,
                                                            depth camera) + bridges + collision counter   [SIMULATED]
  t = 35 s   sewer_bringup/localization.launch.py           both particle filters on the v2 map            [CUSTOM]
  t = 47 s   sewer_manipulation/inspection.launch.py        perception, inspection, arm, LiDAR self-filter [CUSTOM, A2]
  t = 57 s   sewer_bringup/mission_manager.launch.py        blockage detector, Mission Manager, follower    [CUSTOM, A1]
The waits give Gazebo time to spawn the robot and the localizers time to converge before anything moves. The Mission
Manager additionally waits in INITIALIZE for the manipulator's IDLE status (init_timeout).

  t = 20 s   sewer_manipulation/scan_self_filter_node       masks the arm out of /scan -> /scan_self_filtered [CUSTOM]
The localizers (and so the blockage detector, which reads their scan) read /scan_self_filtered, not the raw /scan.
Nothing here replaces robot_sim.launch.py or mission.launch.py. Still OPEN and not made here: moving the disposal tray
outside the entrance (it stays just inside, as in Account 2's world).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch.substitutions import PythonExpression
from launch_ros.actions import Node


def _inc(pkg, name, args):
    path = os.path.join(get_package_share_directory(pkg), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())


def generate_launch_description():
    net = 'sewer_network_v2'                        # the inspection world is built on the v2 network
    args = [
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('world', default_value='sewer_inspection.sdf'),
        DeclareLaunchArgument('disturbed', default_value='false'),
        DeclareLaunchArgument('severity', default_value='1.0'),
        DeclareLaunchArgument('odom_disturbed', default_value='false'),
        DeclareLaunchArgument('odom_severity', default_value='1.0'),
        DeclareLaunchArgument('seed', default_value='0'),
        DeclareLaunchArgument('record', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('demo', default_value='false',
                              description='short mission: only the entry corridor and the first side corridor'),
        DeclareLaunchArgument('speed', default_value='0.7', description='the robot\'s top driving speed [m/s]'),
        DeclareLaunchArgument('require_manipulator', default_value='true'),
        DeclareLaunchArgument('init_timeout', default_value='30.0'),
        # start-up waits [wall s]: shortened from 35 / 47 / 57 (a demo must not sit idle for a minute)
        DeclareLaunchArgument('t_localization', default_value='22.0'),
        DeclareLaunchArgument('t_account2', default_value='30.0'),
        DeclareLaunchArgument('t_mission', default_value='38.0'),
    ]
    sim = _inc('sewer_manipulation', 'inspection_sim.launch.py',
               {'headless': LC('headless'), 'world': LC('world')})
    # The arm can cross the LiDAR plane (a lowered gripper), which the localizers and the blockage detector would read as
    # obstacles. So the LiDAR self-filter starts BEFORE the localizers and they read its output (/scan_self_filtered).
    self_filter = Node(package='sewer_manipulation', executable='scan_self_filter_node', output='screen',
                       parameters=[{'use_sim_time': True}])
    loc = _inc('sewer_bringup', 'localization.launch.py',
               {'filter': 'both', 'network': net, 'disturbed': LC('disturbed'), 'severity': LC('severity'),
                'odom_disturbed': LC('odom_disturbed'), 'odom_severity': LC('odom_severity'), 'seed': LC('seed'),
                'scan_source': '/scan_self_filtered'})
    acc2 = _inc('sewer_manipulation', 'inspection.launch.py', {'record': LC('record'), 'self_filter': 'false'})
    mission = _inc('sewer_bringup', 'mission_manager.launch.py',
                   {'network': net, 'require_manipulator': LC('require_manipulator'),
                    'init_timeout': LC('init_timeout'), 'vmax': LC('speed'),
                    'graph': PythonExpression(["'network_graph_demo' if '", LC('demo'), "'.lower() == 'true' else ''"])})
    # live mission view: map server, static transform and RViz with config/mission.rviz (live map, coverage, detections,
    # mission state). rviz:=true needs a display (WSLg); without it the topics are still published.
    view = _inc('sewer_bringup', 'view_b.launch.py', {'rviz': LC('rviz'), 'network': net, 'rviz_config': 'mission.rviz'})
    return LaunchDescription(args + [
        sim,
        TimerAction(period=12.0, actions=[view]),
        TimerAction(period=12.0, actions=[self_filter]),
        TimerAction(period=LC('t_localization'), actions=[loc]),
        TimerAction(period=LC('t_account2'), actions=[acc2]),
        TimerAction(period=LC('t_mission'), actions=[mission]),
    ])
