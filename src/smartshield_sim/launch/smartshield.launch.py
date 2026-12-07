from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    RegisterEventHandler,
    EmitEvent
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    risk_aware = LaunchConfiguration('risk_aware')
    mode = LaunchConfiguration('mode')
    scenario = LaunchConfiguration('scenario')

    noise_std = LaunchConfiguration('noise_std')
    dropout = LaunchConfiguration('dropout_probability')

    goal_x = LaunchConfiguration('goal_x')
    goal_y = LaunchConfiguration('goal_y')

    gui = LaunchConfiguration('gui')
    timeout = LaunchConfiguration('timeout')

    evaluator = Node(
        package='smartshield_sim',
        executable='evaluation_node',
        output='screen',
        parameters=[{
            'mode': mode,
            'scenario': scenario,
            'timeout': ParameterValue(
                timeout, value_type=float
            )
        }]
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'risk_aware', default_value='true'
        ),

        DeclareLaunchArgument(
            'mode', default_value='risk_aware'
        ),

        DeclareLaunchArgument(
            'scenario', default_value='ideal'
        ),

        DeclareLaunchArgument(
            'noise_std', default_value='0.0'
        ),

        DeclareLaunchArgument(
            'dropout_probability',
            default_value='0.0'
        ),

        DeclareLaunchArgument(
            'goal_x', default_value='9.0'
        ),

        DeclareLaunchArgument(
            'goal_y', default_value='9.0'
        ),

        DeclareLaunchArgument(
            'gui', default_value='true'
        ),

        DeclareLaunchArgument(
            'timeout', default_value='240.0'
        ),

        Node(
            package='smartshield_sim',
            executable='simulator_2d',
            output='screen'
        ),

        Node(
            package='smartshield_sim',
            executable='geometric_lidar',
            output='screen',
            parameters=[{
                'noise_std': ParameterValue(
                    noise_std, value_type=float
                ),
                'dropout_probability': ParameterValue(
                    dropout, value_type=float
                )
            }]
        ),

        Node(
            package='smartshield_sim',
            executable='risk_estimator',
            output='screen'
        ),

        Node(
            package='smartshield_sim',
            executable='motion_controller',
            output='screen',
            parameters=[{
                'risk_aware': ParameterValue(
                    risk_aware, value_type=bool
                )
            }]
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=evaluator,
                on_exit=[
                    EmitEvent(
                        event=Shutdown(
                            reason='Mérés befejezve'
                        )
                    )
                ]
            )
        ),

        evaluator,

        Node(
            package='smartshield_sim',
            executable='autonomous_navigator',
            output='screen',
            parameters=[{
                'goal_x': ParameterValue(
                    goal_x, value_type=float
                ),
                'goal_y': ParameterValue(
                    goal_y, value_type=float
                ),
                'risk_aware': ParameterValue(
                    risk_aware, value_type=bool
                )
            }]
        ),

        Node(
            package='smartshield_sim',
            executable='visualizer_2d',
            output='screen',
            condition=IfCondition(gui)
        )
    ])