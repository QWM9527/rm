import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from ament_index_python.packages import get_package_share_directory

def assemble(context):
    get=lambda key:LaunchConfiguration(key).perform(context)
    for key in ('map','prior_pcd_file','params_file','chassis_params_file'):
        if not os.path.isfile(get(key)):raise RuntimeError(key+' must be an existing calibrated file')
    if get('calibration_confirmed').lower()!='true':raise RuntimeError('Confirm sensor extrinsics, wheel geometry, map and footprint before startup')
    database = get('database_dir')
    for name in ('manifest.json', 'keyframe_poses.csv', 'sc_descriptors.bin'):
        if not os.path.isfile(os.path.join(database, name)):
            raise RuntimeError('Missing FR-SLAM database file: ' + name)
    virtual = get('virtual_sc_database_dir')
    if virtual and not os.path.isdir(virtual):
        raise RuntimeError('Invalid virtual SC directory')
    fr_config = os.path.join(get_package_share_directory('rm_sentry_control'),
                             'config', 'relocalization.yaml')
    nav2=get_package_share_directory('nav2_bringup')
    params=ParameterFile(get('params_file'),allow_substs=True)
    def node(package,executable,name):return Node(package=package,executable=executable,name=name,parameters=[params],output='screen')
    actions=[
        node('livox_ros_driver2','livox_ros_driver2_node','livox_ros_driver2'),
        node('loam_interface','loam_interface_node','loam_interface'),
        node('sensor_scan_generation','sensor_scan_generation_node','sensor_scan_generation'),
        node('terrain_analysis','terrainAnalysis','terrain_analysis'),
        node('terrain_analysis_ext','terrainAnalysisExt','terrain_analysis_ext'),
        Node(package='point_lio', executable='pointlio_mapping', name='point_lio', output='screen',
             parameters=[params, {'prior_pcd.prior_pcd_map_path': get('prior_pcd_file')}]),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[params, {'yaml_filename': get('map')}], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'autostart': True, 'node_names': ['map_server']}]),
        Node(package='rm_fr_relocalization', executable='relocalization',
             name='relocalization', output='screen', parameters=[fr_config, {
                 'database_dir': database, 'prior_map_file': get('prior_pcd_file'),
                 'sc_database_mode': 'unified' if virtual else 'original',
                 'virtual_sc_database_dir': virtual}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav2,'launch','navigation_launch.py')),launch_arguments={
            'namespace':'','params_file':get('params_file'),'use_sim_time':'false','use_composition':'False','autostart':'true'}.items()),
        Node(package='rm_sentry_control',executable='guard',parameters=[get('chassis_params_file'),{'require_localization':True,'require_safety':True,'require_geometry':True}],output='screen'),
        Node(package='rm_sentry_control',executable='localization_monitor',output='screen'),
        Node(package='rm_sentry_control',executable='safety_supervisor',output='screen')]
    return actions

def generate_launch_description():
    own=get_package_share_directory('rm_sentry_control')
    return LaunchDescription([DeclareLaunchArgument('map'),DeclareLaunchArgument('database_dir'),
        DeclareLaunchArgument('virtual_sc_database_dir', default_value=''),DeclareLaunchArgument('prior_pcd_file'),DeclareLaunchArgument('chassis_params_file'),
        DeclareLaunchArgument('params_file',default_value=os.path.join(own,'config','navigation.yaml')),
        DeclareLaunchArgument('calibration_confirmed',default_value='false'),OpaqueFunction(function=assemble)])
