import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def corner_post_sectors(frame_length, frame_width, post_size, margin_deg,
                        offset_x=0.0, offset_y=0.0):
    """Angle sectors [start, end, ...] in degrees covered by the four corner posts.

    Frame is centred on the robot; frame_length runs along +x (forward), frame_width
    along +y (left). (offset_x, offset_y) is the lidar position relative to the frame
    centre. All lengths in mm, angles counter-clockwise in the 'laser' frame.
    """
    hx, hy = frame_length / 2.0, frame_width / 2.0
    sectors = []
    for sx in (1, -1):
        for sy in (1, -1):
            # the four corners of the post in this frame corner
            xs = (sx * (hx - post_size) - offset_x, sx * hx - offset_x)
            ys = (sy * (hy - post_size) - offset_y, sy * hy - offset_y)
            angles = [math.degrees(math.atan2(y, x)) for x in xs for y in ys]
            # posts never straddle +-180 deg here (they sit at the corners), so min/max is fine
            sectors += [min(angles) - margin_deg, max(angles) + margin_deg]
    return sectors


def launch_setup(context, *args, **kwargs):
    def f(name):
        return float(LaunchConfiguration(name).perform(context))

    manual = LaunchConfiguration('ignore_angles').perform(context).strip()
    if manual:
        # e.g. ignore_angles:="29,37, 143,151"
        ignore_angles = [float(v) for v in manual.replace('[', '').replace(']', '').split(',')]
    elif LaunchConfiguration('mask_corner_posts').perform(context).lower() in ('true', '1'):
        ignore_angles = corner_post_sectors(
            f('frame_length'), f('frame_width'), f('post_size'), f('angle_margin'),
            f('lidar_offset_x'), f('lidar_offset_y'))
    else:
        ignore_angles = []

    params = {
        'serial_port': '/dev/ttyUSB0',
        'serial_baudrate': 115200,  # A1 / A2
        # 'serial_baudrate': 256000, # A3
        'frame_id': 'laser',
        'inverted': False,
        'angle_compensate': True,
    }
    if ignore_angles:
        params['ignore_angles'] = [round(a, 2) for a in ignore_angles]

    return [
        Node(
            name='rplidar_composition',
            package='rplidar_ros',
            executable='rplidar_composition',
            output='screen',
            parameters=[params],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        # Corner posts of the Shoprover frame (lidar in the centre)
        DeclareLaunchArgument('mask_corner_posts', default_value='true',
                              description='Blank out the four corner posts of the frame'),
        DeclareLaunchArgument('frame_length', default_value='1000.0',
                              description='Frame length along x (forward) in mm'),
        DeclareLaunchArgument('frame_width', default_value='660.0',
                              description='Frame width along y (left) in mm'),
        DeclareLaunchArgument('post_size', default_value='30.0',
                              description='Edge length of the square corner posts in mm'),
        DeclareLaunchArgument('angle_margin', default_value='2.0',
                              description='Extra degrees blanked on each side of a post'),
        DeclareLaunchArgument('lidar_offset_x', default_value='0.0',
                              description='Lidar x position relative to frame centre in mm'),
        DeclareLaunchArgument('lidar_offset_y', default_value='0.0',
                              description='Lidar y position relative to frame centre in mm'),
        # Manual override: comma separated [start, end] pairs in degrees
        DeclareLaunchArgument('ignore_angles', default_value='',
                              description='Manual sectors "s1,e1,s2,e2,..." in degrees '
                                          '(overrides the corner post calculation)'),
        OpaqueFunction(function=launch_setup),
    ])
