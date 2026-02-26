import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    # ----------------------------------------------------------
    # Launch Arguments
    # ----------------------------------------------------------

    # Ativa ou não o modo de alta resolução da RealSense
    use_high_res = DeclareLaunchArgument("use_high_res", default_value="false")

    save_pdf = DeclareLaunchArgument("save_pdf", default_value="false")
    # Seleciona entre o detector normal e o detector de follow
    follow = DeclareLaunchArgument("follow", default_value="false")
    gesture = DeclareLaunchArgument("use_gesture", default_value="false")
    face = DeclareLaunchArgument("use_face", default_value="false")
    detector = DeclareLaunchArgument("use_detector", default_value="true")

    # Caminho para os modelos YOLO/ReID
    model_path = DeclareLaunchArgument(
        'model_path',
        default_value=os.path.join(
            os.path.expanduser('~'),
            'hera_ws',
            'src',
            'hera_vision',
            'models'
        )
    )

    # ----------------------------------------------------------
    # Vision Nodes
    # ----------------------------------------------------------

    # Detector principal (modo normal)
    detector_node = Node(
        name='detector',
        package='hera_vision',
        executable='detector.py',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_detector')),
        parameters=[{
            'model_path': LaunchConfiguration('model_path'),
            'save_pdf': LaunchConfiguration('save_pdf'),
        }]
    )

    # # Detector alternativo (modo follow)
    # detector_follow_node = Node(
    #     name='detector',
    #     package='hera_vision',
    #     executable='teste_detector.py',
    #     output='screen',
    #     condition=IfCondition(LaunchConfiguration('follow')),
    #     parameters=[{
    #         'model_path': LaunchConfiguration('model_path'),
    #         'reid_model_path': LaunchConfiguration('reid_model_path'),
    #     }]
    # )

    # Reconhecimento facial
    face_node = Node(
        name='face',
        package='hera_vision',
        executable='face_recog.py',
        condition=IfCondition(LaunchConfiguration('use_face')),
        output='screen'
    )

    # Detecção de gestos
    gesture_node = Node(
        name='gesture',
        package='hera_vision',
        executable='gesture_handler.py',
        condition=IfCondition(LaunchConfiguration('use_gesture')),
        output='screen'
    )

    # ----------------------------------------------------------
    # RealSense Configuration (High Resolution)
    # ----------------------------------------------------------

    realsense_high_res = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(get_package_share_directory('realsense2_camera'), 'launch'), '/rs_launch.py']
        ),
        condition=IfCondition(LaunchConfiguration('use_high_res')),
        launch_arguments={
            'pointcloud.enable': 'false',
            'align_depth.enable': 'true',
            'rgb_camera.color_profile': '0,0,0',
            'pointcloud.stream_filter': '0'
        }.items()
    )

    # ----------------------------------------------------------
    # RealSense Configuration (Low Resolution)
    # ----------------------------------------------------------

    realsense_low_res = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(get_package_share_directory('realsense2_camera'), 'launch'), '/rs_launch.py']
        ),
        condition=IfCondition(
            PythonExpression(["'", LaunchConfiguration('use_high_res'), "' == 'false'"])
        ),
        launch_arguments={
            'pointcloud.enable': 'true',
            'align_depth.enable': 'true',
            'rgb_camera.color_profile': '640,480,30',
            'pointcloud.stream_filter': '2'
        }.items()
    )

    # ----------------------------------------------------------
    # Launch Description
    # ----------------------------------------------------------

    return LaunchDescription([
        save_pdf,
        use_high_res,
        realsense_low_res,
        realsense_high_res,
        model_path,
        follow,
        detector,
        face,
        gesture,
        detector_node,
        face_node,
        gesture_node,
    ])
