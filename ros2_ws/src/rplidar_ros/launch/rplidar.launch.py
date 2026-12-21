from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Ecksäulen des Shoprover-Rahmens (1000 x 660 mm, Säulen 30 x 30 mm, Lidar mittig).
# Mit scripts/find_posts.py gemessen, +-1.5 deg Reserve (vorher +-3: Ecken des Footprints lagen im
# blinden Bereich, Stuhlbein an der Ecke wurde nicht gesehen). Paare [start, end] in Grad,
# gegen den Uhrzeigersinn im 'laser'-Frame (0 = vorne, 90 = links).
#   vorne links    gemessen   32 ..   36
#   hinten links   gemessen  147 ..  150
#   hinten rechts  gemessen -148 .. -144
#   vorne rechts   gemessen  -34 ..  -31
CORNER_POSTS = '30.5,37.5, 145.5,151.5, -149.5,-142.5, -35.5,-29.5'


def launch_setup(context, *args, **kwargs):
    params = {
        'serial_port': '/dev/ttyUSB0',
        'serial_baudrate': 115200,  # A1 / A2
        # 'serial_baudrate': 256000, # A3
        'frame_id': 'laser',
        'inverted': False,
        'angle_compensate': True,
    }

    if LaunchConfiguration('mask_corner_posts').perform(context).lower() in ('true', '1'):
        raw = LaunchConfiguration('ignore_angles').perform(context)
        values = [v for v in raw.replace('[', '').replace(']', '').split(',') if v.strip()]
        if values:
            params['ignore_angles'] = [float(v) for v in values]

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
        DeclareLaunchArgument(
            'mask_corner_posts', default_value='true',
            description='Ausgeblendete Winkelbereiche (ignore_angles) aktivieren'),
        DeclareLaunchArgument(
            'ignore_angles', default_value=CORNER_POSTS,
            description='Auszublendende Bereiche "s1,e1,s2,e2,..." in Grad'),
        OpaqueFunction(function=launch_setup),
    ])
