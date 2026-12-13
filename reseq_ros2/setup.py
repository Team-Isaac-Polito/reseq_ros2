from glob import glob

from setuptools import setup

package_name = 'reseq_ros2'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name, f'{package_name}.utils'],
    data_files=[
        (f'share/{package_name}/launch', glob('launch/*launch.py')),
        (f'share/{package_name}/worlds', glob('worlds/*.world')),
        (f'share/{package_name}/config', glob('config/*.yaml') + glob('config/*.xml')),
        (f'share/{package_name}/scripts', glob('scripts/*.py')),
        (f'share/{package_name}/description', glob('description/*.xacro')),
        (f'share/{package_name}/description/macros', glob('description/macros/*.xacro')),
        (f'share/{package_name}/ml-ckpt', glob('ml-ckpt/*')),
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Team ISAAC',
    maintainer_email='team.isaac@polito.it',
    description='ROS2 code for ReseQ robot',
    license='GNU GPL v3.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ftl_controller = reseq_ros2.ftl_controller:main',
            'autonomy_coordinator = reseq_ros2.autonomy_coordinator:main',
            'cmd_vel_mux = reseq_ros2.cmd_vel_mux:main',
            'scaler = reseq_ros2.scaler:main',
            'rcemu = reseq_ros2.rcemu:main',
            'pitch_teleop = reseq_ros2.pitch_teleop:main',
            'detector = reseq_ros2.detector:main',
            'pivot_controller = reseq_ros2.pivot_controller:main',
            'thermal_node = reseq_ros2.thermal_node:main',
            'app_gateway = reseq_ros2.app_gateway:main',
            'thermal_pointcloud_fusion = reseq_ros2.thermal_pointcloud_fusion:main',
            'user_path_publisher = reseq_ros2.user_path_publisher:main',
            'ply_saver = reseq_ros2.ply_saver:main',
            'map_republisher = reseq_ros2.map_republisher:main',
            'tof_obstacle_detector = reseq_ros2.tof_obstacle_detector:main',
            'joint_lift_controller = reseq_ros2.joint_lift_controller:main',
            'geotiff_shutdown_saver = reseq_ros2.geotiff_shutdown_saver:main',
            'track_relay = reseq_ros2.track_relay:main',
            'pitch_joint_sim = reseq_ros2.pitch_joint_sim:main',
        ],
    },
)
