import os
from ament_index_python.packages import get_package_share_directory , get_search_paths
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch import LaunchDescription, Action
import launch
from launch.conditions import IfCondition


def generate_launch_description():  
    # Subject Information
    Subject_Number = "P1"

    # Launch Parameters
    ppg_buffer_length_arg = DeclareLaunchArgument(
        'ppg_buffer_length',
        default_value = "500",
        description = 'PPG buffer length with which BPM is found. The smaller, the less filtering, and the more noise.')
    ppg_buffer_length = LaunchConfiguration('ppg_buffer_length')

    hrv_limit_arg = DeclareLaunchArgument(
        'hrv_limit',
        default_value = "1",
        description = 'Reasonable difference in HR between samples, filters HR.')
    hrv_limit = LaunchConfiguration('hrv_limit')

    scr_min_amplitude_arg = DeclareLaunchArgument(
        'scr_min_amplitude',
        default_value = "0.02",
        description = 'Smallest skin conductance rise (uS) counted as a skin conductance response (SCR).')
    scr_min_amplitude = LaunchConfiguration('scr_min_amplitude')

    liveplot_arg = DeclareLaunchArgument(
        'liveplot',
        default_value = 'true',
        description = 'Show live BPM matplot')
    liveplot = LaunchConfiguration('liveplot')

    # Short log lines: "[WARN] [gsr_detector_node]: ..." instead of
    # "[gsr_detector_node-3] [WARN] [1796057683.303544030] [gsr_detector_node]: ..."
    log_format = SetEnvironmentVariable('RCUTILS_CONSOLE_OUTPUT_FORMAT', '[{severity}] [{name}]: {message}')
    plain_output = '{line}' # launch's own "[<process>-N] " prefix repeats the node name

    # Nodes
    shimmer3_node = Node(
        package='shimmer3_pkg',
        #namespace='Subject_Number',
        executable='shimmer3_node',
        name='shimmer3_node',
        output='screen',
        output_format=plain_output,
        parameters=[{
            'Sensor_Enable': True, 
            'Chunk_Enable': True,
            'Chunk_Length': 128,
            ### For sensor devices
            # Ensure the Bluetooth radio is available by running the '''$ hciconfig''' command.
            # Scan for the Shimmer by running the '''$ hcitool scan''' command.
            'MAC_Addr': '74:D5:C6:52:65:C2',
        }])

    bpm_detector_node = Node(
        package='shimmer3_pkg',
        executable='bpm_detector_node',
        name='bpm_detector_node',
        output='screen',
        output_format=plain_output,
        parameters=[{
            'ppg_buffer_length': ppg_buffer_length,
            'hrv_limit': hrv_limit,
        }] 
    )

    gsr_detector_node = Node(
        package='shimmer3_pkg',
        executable='gsr_detector_node',
        name='gsr_detector_node',
        output='screen',
        output_format=plain_output,
        parameters=[{
            # value_type: so scr_min_amplitude:=1 still arrives as a double
            'scr_min_amplitude': ParameterValue(scr_min_amplitude, value_type=float),
        }]
    )

    matplotter_node = Node(
        package='shimmer3_pkg',
        executable='matplotter_node',
        name='matplotter_node',
        output='screen',
        output_format=plain_output,
        condition=IfCondition(LaunchConfiguration("liveplot"))
        )

    return LaunchDescription([
        # Arguments
        ppg_buffer_length_arg,
        hrv_limit_arg,
        scr_min_amplitude_arg,
        liveplot_arg,

        # Log Messages
        LogInfo(msg=['Shimmer3 settings: ppg_buffer_length=', ppg_buffer_length, ', hrv_limit=', hrv_limit,
                     ', scr_min_amplitude=', scr_min_amplitude, ', liveplot=', liveplot]),
        log_format,

        # Nodes
        shimmer3_node,
        bpm_detector_node,
        gsr_detector_node,
        matplotter_node,
        ])
