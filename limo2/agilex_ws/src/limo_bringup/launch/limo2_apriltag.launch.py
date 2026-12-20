"""limo2_apriltag.launch.py - Dabai DC1 colour camera -> GPU rectify -> GPU AprilTag (Isaac ROS 3.2).

Productised from ~/apriltag_test/apriltag_test.launch.py (2026-10-14). Included by
limo_start.launch.py when use_apriltag:=true; can also be run on its own.

All three run as components in ONE container so images stay in GPU memory (NITROS, zero copy).
Topics (namespace /<ns>/camera): image_raw, camera_info, image_rect, camera_info_rect,
/<ns>/tag_detections (isaac_ros_apriltag_interfaces/AprilTagDetectionArray) and /tf
(frame "tag36h11:<id>" relative to <ns>_camera_optical_frame, which the URDF connects to
<ns>_base_link - see limo_four_diff.xacro camera_link / camera_optical_frame).

tag_size = edge of the BLACK square in metres. 0.039 verified 2026-10-14 against a tape at
0.40 / 0.60 m (about 1-1.5 cm short). The camera calibration is for 1280x720 only.
"""
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

W, H = 1280, 720
# Stable name of the DC1 colour part (/dev/video0 can renumber after a USB re-enumeration).
DEFAULT_DEVICE = '/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Dabai_DC1_CC136530298-video-index0'


def _setup(context, *args, **kwargs):
    ns = LaunchConfiguration('namespace').perform(context)
    cam_ns = '/{}/camera'.format(ns)
    # usb_cam 0.8.1 mangles relative symlinks (by-id -> '../../video0' becomes '/dev/../../video0'),
    # so resolve the stable by-id name to the real /dev/videoN here, at launch time.
    device = os.path.realpath(LaunchConfiguration('video_device').perform(context))

    camera = ComposableNode(
        package='usb_cam', plugin='usb_cam::UsbCamNode', name='usb_cam', namespace=cam_ns,
        parameters=[{
            'video_device': device,
            'image_width': W, 'image_height': H,
            'pixel_format': 'mjpeg2rgb', 'framerate': 30.0,
            'camera_name': 'dabai_dc1',                     # must match camera_name in the yaml
            'frame_id': '{}_camera_optical_frame'.format(ns),
            'camera_info_url': LaunchConfiguration('camera_info_url'),
        }])
    rectify = ComposableNode(
        package='isaac_ros_image_proc', plugin='nvidia::isaac_ros::image_proc::RectifyNode',
        name='rectify', namespace=cam_ns,
        parameters=[{'output_width': W, 'output_height': H}])   # default height is 800 - must match
    apriltag = ComposableNode(
        package='isaac_ros_apriltag', plugin='nvidia::isaac_ros::apriltag::AprilTagNode',
        name='apriltag', namespace=cam_ns,
        parameters=[{'size': LaunchConfiguration('tag_size'),
                     'tag_family': LaunchConfiguration('tag_family'),
                     'max_tags': 8}],
        remappings=[('image', 'image_rect'), ('camera_info', 'camera_info_rect'),
                    ('tag_detections', '/{}/tag_detections'.format(ns)),
                    ('tf', '/tf')])                              # relative 'tf' would become /<ns>/camera/tf
    # Camera image settings (2026-10-14). Backlit scenes (bright windows / glossy floor behind the shelf)
    # turned the tags grey: tag 23 decoded in 1 % of frames. backlight_compensation 2 + contrast 48 gave
    # 100 % / ~80 %; fixed manual exposures lost the tags completely. usb_cam has no parameter for
    # backlight_compensation and sets its own values at start, so apply both with v4l2-ctl afterwards.
    camera_tune = TimerAction(period=8.0, actions=[ExecuteProcess(
        cmd=['v4l2-ctl', '-d', device,
             '-c', 'backlight_compensation=' + LaunchConfiguration('camera_backlight').perform(context),
             '-c', 'contrast=' + LaunchConfiguration('camera_contrast').perform(context)],
        output='screen')])
    # Shelf finder (2026-10-14): leg tags 22/23 -> /<ns>/detected_dock_pose (+ coarse pose, status,
    # reset service). Package limo2_pallet_docking; it only publishes, it never drives.
    pallet_finder = Node(
        package='limo2_pallet_docking', executable='pallet_finder', name='pallet_finder', namespace=ns,
        output='screen', condition=IfCondition(LaunchConfiguration('use_pallet_finder')),
        parameters=[os.path.join(get_package_share_directory('limo2_pallet_docking'), 'config', 'pallet_finder.yaml')])
    return [camera_tune, pallet_finder, ComposableNodeContainer(
        name='apriltag_container', namespace=ns, package='rclcpp_components',
        executable='component_container_mt', output='screen',
        composable_node_descriptions=[camera, rectify, apriltag])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='limo2'),
        DeclareLaunchArgument('tag_size', default_value='0.040', description='black square edge, metres'),
        DeclareLaunchArgument('tag_family', default_value='tag36h11',
                              description='cuAprilTag (CUDA backend) supports tag36h11 only'),
        DeclareLaunchArgument('video_device', default_value=DEFAULT_DEVICE),
        DeclareLaunchArgument('camera_info_url',
                              default_value='package://limo_bringup/param/camera_info/dabai_dc1_1280x720.yaml'),
        DeclareLaunchArgument('use_pallet_finder', default_value='true'),
        DeclareLaunchArgument('camera_backlight', default_value='2', description='v4l2 backlight_compensation 0..2'),
        DeclareLaunchArgument('camera_contrast', default_value='48', description='v4l2 contrast 0..64 (camera default 32)'),
        OpaqueFunction(function=_setup),
    ])
