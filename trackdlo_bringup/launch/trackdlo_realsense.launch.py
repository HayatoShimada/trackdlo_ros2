# Copyright 2026 Hayato Shimada
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd
"""
trackdlo_realsense.launch.py
カメラドライバ（realsense2_camera）とトラッキングノード群を1ファイルで一括起動する。

使用例:
  ros2 launch trackdlo_bringup trackdlo_realsense.launch.py
  ros2 launch trackdlo_bringup trackdlo_realsense.launch.py segmentation_mode:=sam2
  ros2 launch trackdlo_bringup trackdlo_realsense.launch.py color_profile:=1280x720x15
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    bringup_dir = get_package_share_directory('trackdlo_bringup')
    realsense_dir = get_package_share_directory('realsense2_camera')
    params_file = os.path.join(bringup_dir, 'config', 'realsense_params.yaml')

    rviz = LaunchConfiguration('rviz')
    color_profile = LaunchConfiguration('color_profile').perform(context)
    depth_profile = LaunchConfiguration('depth_profile').perform(context)
    serial_no = LaunchConfiguration('serial_no').perform(context)

    # trackdlo_node は常に external モードで動作する。
    # マスクの生成は hsv_segmentation / sam2_segmentation ノードが担い、
    # /trackdlo/segmentation_mask トピック経由で渡す。

    return [
        # ------------------------------------------------------------------
        # realsense2_camera: カメラドライバ
        # ------------------------------------------------------------------
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(realsense_dir, 'launch', 'rs_launch.py')
            ),
            launch_arguments={
                # 解像度・FPS（launch 引数で変更可能）
                'rgb_camera.color_profile': color_profile,
                'depth_module.depth_profile': depth_profile,
                # depth を color フレームに位置合わせ（trackdlo が aligned depth を要求）
                'align_depth.enable': 'true',
                # 点群配信（将来のフィルタ処理・可視化向け）
                'pointcloud.enable': 'true',
                'pointcloud.ordered_pc': 'true',
                # 深度ノイズ低減フィルタ
                'temporal_filter.enable': 'true',
                # 複数台接続時はシリアル番号で指定（空文字列 = 自動選択）
                'serial_no': serial_no,
                # camera_namespace='' にすることでトピックが /camera/* になる。
                # デフォルト camera_namespace=camera, camera_name=camera だと
                # /camera/camera/* という二重パスになってしまう。
                'camera_namespace': '',
                'camera_name': 'camera',
            }.items(),
        ),

        # ------------------------------------------------------------------
        # TrackDLO C++ tracking node
        # マスク生成は hsv_segmentation / sam2_segmentation に委譲するため
        # segmentation_mode は常に external。
        # ------------------------------------------------------------------
        Node(
            package='trackdlo_core',
            executable='trackdlo',
            name='trackdlo',
            output='screen',
            parameters=[params_file, {'segmentation_mode': 'external'}],
        ),

        # ------------------------------------------------------------------
        # Python initialization node
        # hsv_segmentation が /trackdlo/segmentation_mask を配信するため
        # use_external_mask=True で同じマスクを使用する。
        # ------------------------------------------------------------------
        Node(
            package='trackdlo_core',
            executable='init_tracker',
            name='init_tracker',
            output='screen',
            parameters=[params_file, {'use_external_mask': True}],
        ),

        # ------------------------------------------------------------------
        # HSV Segmentation (segmentation_mode:=internal のときのみ起動)
        # /camera/color/image_raw を受け取り /trackdlo/segmentation_mask を配信
        # GUI は不要なので enable_gui=False で上書き（YAML デフォルト true を無効化）
        # ------------------------------------------------------------------
        Node(
            package='trackdlo_segmentation',
            executable='hsv_segmentation',
            name='hsv_segmentation',
            output='screen',
            parameters=[params_file, {'enable_gui': False}],
            condition=LaunchConfigurationEquals('segmentation_mode', 'internal'),
        ),

        # ------------------------------------------------------------------
        # Composite View (4-panel display)
        # ------------------------------------------------------------------
        Node(
            package='trackdlo_utils',
            executable='composite_view',
            name='composite_view',
            output='screen',
            parameters=[params_file],
        ),

        # ------------------------------------------------------------------
        # CPD-LLE Parameter Tuner
        # ------------------------------------------------------------------
        Node(
            package='trackdlo_utils',
            executable='param_tuner',
            name='param_tuner',
            output='screen',
        ),

        # ------------------------------------------------------------------
        # SAM2 Segmentation (segmentation_mode:=sam2 のときのみ起動)
        # ------------------------------------------------------------------
        Node(
            package='trackdlo_segmentation',
            executable='sam2_segmentation',
            name='sam2_segmentation',
            output='screen',
            parameters=[params_file],
            condition=LaunchConfigurationEquals('segmentation_mode', 'sam2'),
        ),

        # ------------------------------------------------------------------
        # RViz2
        # ------------------------------------------------------------------
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=[
                '-d', os.path.join(bringup_dir, 'rviz', 'tracking.rviz')
            ],
            condition=IfCondition(rviz),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Launch RViz2 for visualization',
        ),
        DeclareLaunchArgument(
            'segmentation_mode', default_value='internal',
            description='Segmentation: internal (HSV), external, sam2',
            choices=['internal', 'external', 'sam2'],
        ),
        DeclareLaunchArgument(
            'color_profile', default_value='424x240x30',
            description='Color camera profile: WIDTHxHEIGHTxFPS (e.g. 1280x720x15)',
        ),
        DeclareLaunchArgument(
            'depth_profile', default_value='424x240x30',
            description='Depth camera profile: WIDTHxHEIGHTxFPS',
        ),
        DeclareLaunchArgument(
            'serial_no', default_value='',
            description='RealSense serial number (empty = auto-select)',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
