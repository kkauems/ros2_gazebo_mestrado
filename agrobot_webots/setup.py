import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'agrobot_webots'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'protos'), glob('protos/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config', 'waypoints'),
            glob('config/waypoints/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*.stl')),
        (os.path.join('share', package_name, 'web'),
            [f for f in glob('web/*') if os.path.isfile(f)]),
        (os.path.join('share', package_name, 'web', 'js'), glob('web/js/*.js')),
        # Controlador da pessoa dos testes da camada de segurança
        # (scripts/teste_pessoa.py).
        (os.path.join('share', package_name, 'controllers', 'pessoa_teste'),
            glob('controllers/pessoa_teste/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kkauesm',
    maintainer_email='kkauesm@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'goal_navigator = agrobot_webots.goal_navigator:main',
            'waypoint_mission = agrobot_webots.waypoint_mission:main',
            'wheel_slip_monitor = agrobot_webots.wheel_slip_monitor:main',
            'data_recorder = agrobot_webots.data_recorder:main',
            'cmd_vel_mux = agrobot_webots.cmd_vel_mux:main',
            'teleop_keyboard = agrobot_webots.teleop_keyboard:main',
            'operator_bridge = agrobot_webots.operator_bridge:main',
            'operator_web = agrobot_webots.operator_web:main',
            'lidar_merge = agrobot_webots.lidar_merge:main',
            'stable_map = agrobot_webots.stable_map:main',
            'row_heading = agrobot_webots.row_heading:main',
            'slope_slip = agrobot_webots.slope_slip:main',
            'wheel_calibration = agrobot_webots.wheel_calibration:main',
            'gnss_localizer = agrobot_webots.gnss_localizer:main',
        ],
    },
)
