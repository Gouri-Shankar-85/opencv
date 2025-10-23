from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    package_dir = get_package_share_directory('opencv_tutorial')
    
    config_path = os.path.join(package_dir, 'config', 'opencv_params.yaml')
    
    config_path_arg = DeclareLaunchArgument(
        'config_path',
        default_value = config_path,
        description = 'Path to the configuration YAML file',
    )
    
    # image_publisher_node = Node(
    #     package='opencv_tutorial',
    #     executable='image_loader',
    #     name='image_publisher',
    #     parameters=[LaunchConfiguration('config_path')],
    #     output='screen',        
    # )
    
    # binary_threshold_node = Node(
    #     package='opencv_tutorial',
    #     executable='binary_threshold',
    #     name='image_threshold',
    #     parameters=[[LaunchConfiguration('config_path')],
    #     output='screen',        
    # )
    
    # red_color_detection_node = Node(
    #     package='opencv_tutorial',
    #     executable='red_color_detection',
    #     name='red_color_detection',
    #     parameters=[LaunchConfiguration('config_path')],
    #     output='screen',        
    # )
    
    # image_sharpen_node = Node(
    #     package='opencv_tutorial',
    #     executable='image_sharpen',
    #     name='image_sharpen',
    #     parameters=[LaunchConfiguration('config_path')],
    #     output='screen',        
    # )
    
    # edge_detection_node = Node(
    #     package='opencv_tutorial',
    #     executable='edge_detection',
    #     name='edge_detection',
    #     parameters=[LaunchConfiguration('config_path')],
    #     output='screen',        
    # )
    
    shape_detection_node = Node(
        package='opencv_tutorial',
        executable='shape_detection',
        name='shape_detection',
        parameters=[LaunchConfiguration('config_path')],
        output='screen',        
    )
    
    return LaunchDescription([
        config_path_arg,
        # image_publisher_node
        # binary_threshold_node
        # red_color_detection_node
        # image_sharpen_node
        # edge_detection_node   
        shape_detection_node
    ])