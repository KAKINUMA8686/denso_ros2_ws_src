import launch
import launch_ros.actions

def generate_launch_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='denso_arm_position_control',
            executable='initialize_arm',
            name='initialize_arm',
            output='screen',
        ),
    ])