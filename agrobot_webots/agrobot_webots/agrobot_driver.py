import array
import ctypes
import json
import math
import os
import time

from agrobot_webots import geodesy
from agrobot_webots.gnss_model import (canopy_from_tree, FIX, FLOAT, NONE,
                                       RtkReceiver, VERTICAL_FACTOR)
from agrobot_webots.sensor_noise import random_seed, SensorNoise
import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import (CameraInfo, Image, Imu, JointState, LaserScan,
                             NavSatFix, NavSatStatus, PointCloud2, PointField)
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import TransformBroadcaster

# Variâncias da /imu/data: dizem ao EKF quanto confiar em cada medida. Com
# sensorNoise (sensor_noise.py) a orientação deriva alguns graus por missão e
# o giroscópio tem ~0,05 °/s de ruído por amostra; estes valores cobrem isso.
IMU_ORIENTATION_VARIANCE = 0.0004   # (0.02 rad)^2, ~1 grau
IMU_GYRO_VARIANCE = 0.0001          # (0.01 rad/s)^2
IMU_ACCEL_VARIANCE = 0.01           # (0.1 m/s^2)^2

# Desvio-padrão das velocidades das rodas em /wheel/odom: um piso pequeno
# mais uma parte proporcional ao movimento (como o modelo de odometria do
# Probabilistic Robotics). Parado, o EKF quase não acumula incerteza; andando,
# ela cresce mais ao longo do movimento (vx) do que de lado (vy).
WHEEL_STD_FLOOR = 0.002             # m/s
WHEEL_VX_STD_PER_SPEED = 0.10       # 10% de |v|
WHEEL_VY_STD_PER_SPEED = 0.05       # deriva lateral: 5% de |v| ...
WHEEL_VY_STD_PER_TURN = 0.05        # ... + 0,05 m/s por rad/s (skid-steer)

# Câmera RGB-D do VSLAM (VslamCamera.proto). Nomes de tópico como os do
# realsense-ros; a profundidade já sai registrada à cor.
VSLAM_COLOR_DEVICE = 'vslam_color'
VSLAM_DEPTH_DEVICE = 'vslam_depth'
VSLAM_FRAME = 'vslam_camera_optical_frame'
VSLAM_COLOR_TOPIC = '/vslam_camera/color/image_raw'
VSLAM_COLOR_INFO_TOPIC = '/vslam_camera/color/camera_info'
VSLAM_DEPTH_TOPIC = '/vslam_camera/aligned_depth_to_color/image_raw'
VSLAM_DEPTH_INFO_TOPIC = '/vslam_camera/aligned_depth_to_color/camera_info'
# Média do custo de publicação no log a cada tantos segundos de simulação.
VSLAM_LOG_PERIOD = 60.0

# Câmera RGB de aquisição de dados (DataCamera.proto): só cor, resolução alta
# e taxa baixa. Não entra na localização.
DATA_CAMERA_DEVICE = 'data_camera'
DATA_CAMERA_FRAME = 'data_camera_optical_frame'
DATA_CAMERA_IMAGE_TOPIC = '/data_camera/image_raw'
DATA_CAMERA_INFO_TOPIC = '/data_camera/camera_info'
DATA_CAMERA_ENABLE_SERVICE = '/data_camera/enable'
DATA_CAMERA_LOG_PERIOD = 60.0

# Receptor GNSS RTK (gps:=true): o GPS do Webots dá a posição verdadeira da
# antena em latitude/longitude (WorldInfo.gpsCoordinateSystem "WGS84"); o
# erro e o estado da solução (fixo, flutuante, autônomo) vêm do gnss_model.
GNSS_DEVICE = 'gnss'
GNSS_FRAME = 'gnss_link'
GNSS_FIX_TOPIC = '/gps/fix'
GNSS_STATE_TOPIC = '/gps/rtk_state'
# Semente do GNSS a partir da do ruído: outra sequência, mesma repetição.
GNSS_SEED_OFFSET = 7919
# Antena no base_link (GPS do agrobot.proto, gnss_link do URDF).
GNSS_ANTENNA_OFFSET = (0.0, 0.0, 0.88)
GNSS_SERVICES = (NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GLONASS
                 | NavSatStatus.SERVICE_COMPASS
                 | NavSatStatus.SERVICE_GALILEO)


def quaternion_from_matrix(m):
    """Quaternion (x, y, z, w) de uma matriz de rotação 3x3 em lista."""
    r00, r01, r02, r10, r11, r12, r20, r21, r22 = m
    trace = r00 + r11 + r22
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        return ((r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s, 0.25 * s)
    if r00 > r11 and r00 > r22:
        s = 2.0 * math.sqrt(1.0 + r00 - r11 - r22)
        return (0.25 * s, (r01 + r10) / s, (r02 + r20) / s, (r21 - r12) / s)
    if r11 > r22:
        s = 2.0 * math.sqrt(1.0 + r11 - r00 - r22)
        return ((r01 + r10) / s, 0.25 * s, (r12 + r21) / s, (r02 - r20) / s)
    s = 2.0 * math.sqrt(1.0 + r22 - r00 - r11)
    return ((r02 + r20) / s, (r12 + r21) / s, 0.25 * s, (r10 - r01) / s)


# LiDAR de segurança (front_lidar, modelo Delta-2A): 360 graus na frente do
# robô, 15 cm acima do chão. Para trás e para os lados, parte dos raios bate
# nas rodas e nos motores; esses raios saem como NaN (sem leitura), senão o
# collision_monitor veria o próprio robô e pararia para sempre. A caixa do
# robô no base_link, um pouco maior que a pegada do Nav2 (1,2 x 1,12 m):
SAFETY_LIDAR_DEVICE = 'front_lidar'
SAFETY_LIDAR_FRAME = 'front_lidar_link'
SAFETY_LIDAR_X = 0.65               # posição no base_link (agrobot.proto)
SELF_BOX_X = (-0.65, 0.62)
SELF_BOX_Y = (-0.58, 0.58)

# LiDAR 3D (lidar3d, modelo Helios-16P) no topo: nuvem em /lidar3d/points,
# no frame do sensor, só com os pontos válidos (x, y, z em float32).
LIDAR3D_DEVICE = 'lidar3d'
LIDAR3D_FRAME = 'lidar3d_link'
LIDAR3D_TOPIC = '/lidar3d/points'
LIDAR3D_LOG_PERIOD = 60.0


def lidar_angles(fov, count):
    """
    Ângulos (rad) dos raios de um Lidar do Webots, na ordem da range image.

    O Webots vai da esquerda (+fov/2) para a direita. Com 360 graus cada raio
    fica no meio da sua fatia de fov/count (o primeiro em +fov/2 - meio
    passo); com menos, o primeiro e o último ficam nas bordas. Conferido com
    a nuvem de pontos do Webots (AGROBOT_LIDAR_CHECK=1).
    """
    if fov > 2.0 * math.pi - 1e-3:
        step = fov / count
        return fov / 2.0 - step * (np.arange(count) + 0.5)
    return fov / 2.0 - fov / max(count - 1, 1) * np.arange(count)


def mask_self_hits(ranges, angles, lidar_x, box_x, box_y):
    """
    Troca por NaN os raios cujo ponto cai dentro da caixa do robô.

    ranges e angles na mesma ordem; o LiDAR em (lidar_x, 0) no base_link.
    """
    ranges = np.array(ranges, dtype=np.float32)
    with np.errstate(invalid='ignore'):
        x = lidar_x + ranges * np.cos(angles)
        y = ranges * np.sin(angles)
        inside = ((x >= box_x[0]) & (x <= box_x[1])
                  & (y >= box_y[0]) & (y <= box_y[1]))
    ranges[inside] = np.nan
    return ranges


def lidar_directions(fov, count, vertical_fov, layers):
    """
    Vetores unitários (layers*count, 3) dos raios de um Lidar do Webots.

    Na ordem da range image: canal a canal, do mais alto para o mais baixo,
    e em cada canal da esquerda para a direita.
    """
    azimuth = lidar_angles(fov, count)
    if layers > 1:
        elevation = (vertical_fov / 2.0
                     - vertical_fov / (layers - 1) * np.arange(layers))
    else:
        elevation = np.zeros(1)
    azimuth, elevation = np.meshgrid(azimuth, elevation)
    return np.stack([
        np.cos(elevation) * np.cos(azimuth),
        np.cos(elevation) * np.sin(azimuth),
        np.sin(elevation),
    ], axis=-1).reshape(-1, 3).astype(np.float32)


# Sem /cmd_vel por mais que isto (s de simulação), o robô para. O Nav2 e a
# teleoperação publicam continuamente enquanto andam; se o nó que comandava
# cai (ou o operador some), o robô não segue com o último comando.
CMD_VEL_TIMEOUT = 1.0


WHEEL_JOINTS = [
    'front_left_wheel_joint',
    'rear_left_wheel_joint',
    'front_right_wheel_joint',
    'rear_right_wheel_joint',
]


class AgrobotDriver:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        self.time_step = int(self.robot.getBasicTimeStep())
        self.wheel_radius = float(properties.get('wheelRadius', 0.22))
        # Calibração do raio efetivo (distância verdadeira / distância das
        # rodas, medida pelo wheel_calibration.py): só na odometria, o
        # comando dos motores continua com o raio nominal. O launch troca
        # com wheel_radius_scale (auto: config/wheel_calibration.yaml).
        self.wheel_radius_scale = float(
            properties.get('wheelRadiusScale', 1.0))
        self.wheel_separation = float(properties.get('wheelSeparation', 0.96))
        # Skid-steer escorrega nas curvas: a separação efetiva é maior.
        self.wheel_separation_scale = float(
            properties.get('wheelSeparationScale', 1.0))
        # false quando o robot_localization (EKF) publica /odom e o TF
        # odom -> base_link; o simulation.launch.py troca com ekf:=true.
        self.publish_odom = properties.get(
            'publishOdom', 'true').strip().lower() == 'true'
        # Ruído realista nos sensores (sensor_noise.py). O simulation.launch.py
        # troca com sensor_noise:=false e noise_seed:=N (0 = semente nova).
        self.noise = None
        if properties.get('sensorNoise', 'false').strip().lower() == 'true':
            seed = int(properties.get('noiseSeed', '0'))
            self.noise = SensorNoise(seed if seed > 0 else random_seed())
        self.imu_reading = None
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        self.last_cmd_time = None

        self.left_motors = [
            self.get_motor('front_left_wheel_joint'),
            self.get_motor('rear_left_wheel_joint'),
        ]
        self.right_motors = [
            self.get_motor('front_right_wheel_joint'),
            self.get_motor('rear_right_wheel_joint'),
        ]
        self.left_sensors = [
            self.get_sensor('front_left_wheel_joint_sensor'),
            self.get_sensor('rear_left_wheel_joint_sensor'),
        ]
        self.right_sensors = [
            self.get_sensor('front_right_wheel_joint_sensor'),
            self.get_sensor('rear_right_wheel_joint_sensor'),
        ]
        # O yaw das rodas erra muito nos giros (skid-steer derrapa);
        # quando houver IMU, o yaw da odometria vem dela.
        self.imu = self.robot.getDevice('imu')
        if self.imu is not None:
            self.imu.enable(self.time_step)
        self.imu_yaw_offset = None
        self.gyro = self.robot.getDevice('gyro')
        if self.gyro is not None:
            self.gyro.enable(self.time_step)
        self.accelerometer = self.robot.getDevice('accelerometer')
        if self.accelerometer is not None:
            self.accelerometer.enable(self.time_step)

        # O Ros2Lidar do webots_ros2_driver carimba o /scan com tempo 0
        # (o relógio do nó dele não avança), e o Nav2 descarta tudo.
        # Por isso o scan é publicado aqui, com o mesmo relógio da odometria.
        self.lidar = self.robot.getDevice(SAFETY_LIDAR_DEVICE)
        self.lidar_period = self.period_property(
            properties, 'safetyLidarPeriod', 160, minimum=self.time_step)
        self.lidar.enable(self.lidar_period)
        self.lidar_angles = None
        # Ler a range image antes da primeira amostra derruba o controlador.
        self.next_scan_time = 2 * self.lidar_period / 1000.0
        self.init_lidar3d(properties)
        # AGROBOT_LIDAR_CHECK=1: confere uma vez a geometria dos raios (ângulos
        # e canais) com a nuvem de pontos do próprio Webots e sai no log.
        self.lidar_check = os.environ.get('AGROBOT_LIDAR_CHECK') == '1'
        if self.lidar_check:
            self.lidar.enablePointCloud()
            if self.lidar3d_period_ms > 0:
                self.lidar3d.enablePointCloud()

        # Pose verdadeira pelo Supervisor (supervisor TRUE no agrobot.proto),
        # só para medir erros: nada da localização a usa.
        self.robot_node = (self.robot.getSelf()
                           if hasattr(self.robot, 'getSelf') else None)
        self.init_vslam_camera(properties)
        self.init_data_camera(properties)
        self.init_gnss(properties)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        # Odometria só das rodas (yaw também das rodas), entrada do EKF.
        self.wheel_x = 0.0
        self.wheel_y = 0.0
        self.wheel_yaw = 0.0
        self.last_left = None
        self.last_right = None
        self.last_time = None

        rclpy.init(args=None)
        self.node = rclpy.create_node('agrobot_driver')
        self.node.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10,
        )
        # Sem /clock, os nós com use_sim_time ficam com o tempo parado em 0
        # (timers não disparam, e os publicadores do webots_ros2_driver,
        # como câmera e range finder, carimbam tudo com 0).
        self.clock_publisher = self.node.create_publisher(Clock, '/clock', 10)
        if self.publish_odom:
            self.odom_publisher = self.node.create_publisher(
                Odometry, '/odom', 10)
            self.tf_broadcaster = TransformBroadcaster(self.node)
        self.wheel_odom_publisher = self.node.create_publisher(
            Odometry, '/wheel/odom', 10)
        self.imu_publisher = self.node.create_publisher(
            Imu, '/imu/data', qos_profile_sensor_data)
        self.scan_publisher = self.node.create_publisher(
            LaserScan, '/scan', qos_profile_sensor_data)
        if self.lidar3d_period_ms > 0:
            self.lidar3d_publisher = self.node.create_publisher(
                PointCloud2, LIDAR3D_TOPIC, qos_profile_sensor_data)
            self.node.get_logger().info(
                f'LiDAR 3D: {self.lidar3d_layers} canais x '
                f'{self.lidar3d_columns} colunas a cada '
                f'{self.lidar3d_period_ms} ms em {LIDAR3D_TOPIC}.')
        self.joint_state_publisher = self.node.create_publisher(
            JointState, '/joint_states', 10)
        if self.robot_node is not None:
            self.ground_truth_publisher = self.node.create_publisher(
                Odometry, '/ground_truth/odom', 10)
        if self.vslam_period_ms > 0:
            # Reliable: é o padrão do rgbd_sync do RTAB-Map; best effort,
            # como no /scan, não casaria com ele.
            camera_qos = QoSProfile(
                depth=5, reliability=ReliabilityPolicy.RELIABLE)
            self.vslam_color_publisher = self.node.create_publisher(
                Image, VSLAM_COLOR_TOPIC, camera_qos)
            self.vslam_color_info_publisher = self.node.create_publisher(
                CameraInfo, VSLAM_COLOR_INFO_TOPIC, camera_qos)
            self.vslam_depth_publisher = self.node.create_publisher(
                Image, VSLAM_DEPTH_TOPIC, camera_qos)
            self.vslam_depth_info_publisher = self.node.create_publisher(
                CameraInfo, VSLAM_DEPTH_INFO_TOPIC, camera_qos)
            self.node.get_logger().info(
                f'Câmera do VSLAM: {self.vslam_width} x {self.vslam_height} '
                f'a cada {self.vslam_period_ms} ms.')
        elif self.vslam_missing:
            self.node.get_logger().warn(
                f'{VSLAM_COLOR_DEVICE} ou {VSLAM_DEPTH_DEVICE} não existe no '
                'robô; a câmera do VSLAM fica desligada.')
        if self.data_period_ms > 0:
            self.data_image_publisher = self.node.create_publisher(
                Image, DATA_CAMERA_IMAGE_TOPIC,
                QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE))
            self.data_info_publisher = self.node.create_publisher(
                CameraInfo, DATA_CAMERA_INFO_TOPIC,
                QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE))
            # Liga e desliga em execução: desligada, o Webots não a renderiza.
            self.node.create_service(
                SetBool, DATA_CAMERA_ENABLE_SERVICE,
                self.data_camera_enable_callback)
            self.node.get_logger().info(
                f'Câmera de aquisição: {self.data_width} x {self.data_height} '
                f'a cada {self.data_period_ms} ms.')
        elif self.data_missing:
            self.node.get_logger().warn(
                f'{DATA_CAMERA_DEVICE} não existe no robô; a câmera de '
                'aquisição fica desligada.')
        if self.gnss_period_ms > 0:
            self.gnss_publisher = self.node.create_publisher(
                NavSatFix, GNSS_FIX_TOPIC, 10)
            self.gnss_state_publisher = self.node.create_publisher(
                String, GNSS_STATE_TOPIC, 10)
            self.node.get_logger().info(
                f'GNSS RTK a cada {self.gnss_period_ms} ms em {GNSS_FIX_TOPIC}'
                f' ({len(self.gnss_canopies)} copas no mundo; degradação '
                f'pelas copas {"ligada" if self.rtk.degradation else "desligada"}'
                f'{", ideal" if self.rtk.ideal else ""}).')
        elif self.gnss_warning:
            self.node.get_logger().warn(self.gnss_warning)
        if self.noise is not None:
            self.node.get_logger().info(
                'Sensores com ruído (IMU, encoders, LiDARs e câmera RGB-D), '
                f'semente {self.noise.seed}; repita com '
                f'noise_seed:={self.noise.seed}.')
        else:
            self.node.get_logger().info('Sensores sem ruído (ideais).')
        self.node.get_logger().info('Controlador Webots do agrobot iniciado.')

    def period_property(self, properties, name, default, minimum=0):
        """Período em ms de uma propriedade do plugin (múltiplo do passo)."""
        period = int(properties.get(name, default))
        if period <= 0 and minimum <= 0:
            return 0
        period = max(period, minimum)
        if period % self.time_step != 0:
            raise RuntimeError(
                f'{name} ({period} ms) tem que ser múltiplo do passo do '
                f'Webots ({self.time_step} ms).')
        return period

    def init_lidar3d(self, properties):
        """Liga o LiDAR 3D do topo (lidar3dPeriod 0, de lidar3d:=false, desliga)."""
        self.lidar3d = self.robot.getDevice(LIDAR3D_DEVICE)
        self.lidar3d_period_ms = 0
        if self.lidar3d is None:
            return
        self.lidar3d_period_ms = self.period_property(
            properties, 'lidar3dPeriod', 96)
        if self.lidar3d_period_ms == 0:
            return
        self.lidar3d.enable(self.lidar3d_period_ms)
        self.lidar3d_enable_ms = round(self.robot.getTime() * 1000.0)
        self.lidar3d_columns = self.lidar3d.getHorizontalResolution()
        self.lidar3d_layers = self.lidar3d.getNumberOfLayers()
        self.lidar3d_directions = lidar_directions(
            self.lidar3d.getFov(), self.lidar3d_columns,
            self.lidar3d.getVerticalFov(), self.lidar3d_layers)
        self.lidar3d_cost = 0.0
        self.lidar3d_count = 0
        self.lidar3d_next_log = LIDAR3D_LOG_PERIOD

    def init_gnss(self, properties):
        """
        Liga o receptor GNSS RTK (gnssPeriod 0, o padrão, desliga; o
        simulation.launch.py troca com gps:=true).

        As copas das oliveiras do mundo (nós OliveTree) são lidas pelo
        Supervisor uma vez: elas obstruem os satélites virtuais do
        gnss_model.
        """
        self.gnss_period_ms = 0
        self.gnss_warning = ''
        period = self.period_property(properties, 'gnssPeriod', 0)
        if period == 0:
            return
        self.gnss = self.robot.getDevice(GNSS_DEVICE)
        if self.gnss is None:
            self.gnss_warning = (f'{GNSS_DEVICE} não existe no robô; o GNSS '
                                 'fica desligado.')
            return
        if self.gnss.getCoordinateSystem() != self.gnss.WGS84:
            self.gnss_warning = (
                'O mundo não tem referência geográfica (WorldInfo.'
                'gpsCoordinateSystem "WGS84" e gpsReference); o GNSS fica '
                'desligado. Só a plantação e o olival têm.')
            return
        self.gnss_canopies = self.read_canopies()
        degradation = properties.get(
            'gnssDegradation', 'true').strip().lower() == 'true'
        if self.noise is not None:
            self.rtk = RtkReceiver(self.noise.seed + GNSS_SEED_OFFSET,
                                   self.gnss_canopies,
                                   degradation=degradation)
        else:
            # Sensores ideais (sensor_noise:=false): sempre fixo, sem erro.
            self.rtk = RtkReceiver(0, ideal=True)
        # Nó da antena no mundo (Supervisor), para a posição verdadeira dela
        # na obstrução das copas. A API Python pede a etiqueta do device.
        tag = getattr(self.gnss, '_tag', None)
        self.gnss_node = (self.robot.getFromDevice(tag)
                          if tag is not None
                          and hasattr(self.robot, 'getFromDevice') else None)
        self.gnss.enable(period)
        self.gnss_period_ms = period
        self.gnss_enable_ms = round(self.robot.getTime() * 1000.0)
        self.gnss_state = None

    def read_canopies(self):
        """Elipsoides das copas (gnss_model.canopy_from_tree) do mundo."""
        if not hasattr(self.robot, 'getRoot'):
            return []
        children = self.robot.getRoot().getField('children')
        canopies = []
        for i in range(children.getCount()):
            node = children.getMFNode(i)
            if node is None or node.getTypeName() != 'OliveTree':
                continue
            x, y, z = node.getField('translation').getSFVec3f()
            canopies.append(canopy_from_tree(
                x, y, z,
                node.getField('height').getSFFloat(),
                node.getField('trunkHeight').getSFFloat(),
                node.getField('crownRadius').getSFFloat()))
        return canopies

    def init_vslam_camera(self, properties):
        # O Ros2Camera e o Ros2RangeFinder do webots_ros2_driver carimbam com
        # o relógio do nó deles e rodam antes do /clock deste passo; cor e
        # profundidade são publicadas aqui, como o /scan, com um só carimbo.
        period = int(properties.get('vslamCameraPeriod', 96))
        self.vslam_period_ms = 0
        self.vslam_missing = False
        if period <= 0:
            return
        self.vslam_color = self.robot.getDevice(VSLAM_COLOR_DEVICE)
        self.vslam_depth = self.robot.getDevice(VSLAM_DEPTH_DEVICE)
        if self.vslam_color is None or self.vslam_depth is None:
            self.vslam_missing = True
            return
        if period % self.time_step != 0:
            raise ValueError(
                f'vslamCameraPeriod ({period} ms) tem que ser múltiplo do '
                f'passo da simulação ({self.time_step} ms).')
        width = self.vslam_color.getWidth()
        height = self.vslam_color.getHeight()
        fov = self.vslam_color.getFov()
        # Com resolução e FOV iguais, a profundidade fica registrada à cor.
        if (self.vslam_depth.getWidth(), self.vslam_depth.getHeight()) != (
                width, height) or abs(self.vslam_depth.getFov() - fov) > 1e-6:
            raise ValueError(
                'vslam_color e vslam_depth precisam ter a mesma resolução e '
                'o mesmo FOV.')
        self.vslam_period_ms = period
        self.vslam_width = width
        self.vslam_height = height
        self.vslam_camera_info = self.make_camera_info(
            width, height, fov, VSLAM_FRAME)
        self.vslam_color.enable(period)
        self.vslam_depth.enable(period)
        # Os dois sensores atualizam a cada período contado de agora. Publicar
        # pelo tempo inteiro em ms (e não por "now >= próximo", que acumula
        # erro de ponto flutuante) garante que a imagem é a do carimbo.
        self.vslam_enable_ms = round(self.robot.getTime() * 1000.0)
        self.vslam_frames = 0
        self.vslam_cost = 0.0
        self.vslam_next_log = VSLAM_LOG_PERIOD

    def init_data_camera(self, properties):
        # Publicada aqui, e não pelo Ros2Camera do webots_ros2_driver, pelo
        # mesmo motivo da câmera do VSLAM: o carimbo tem que ser o do passo
        # em que a imagem foi feita, para casar com o TF na georreferência.
        # Sem a propriedade (ou com 0) a câmera fica desligada.
        period = int(properties.get('dataCameraPeriod', 0))
        self.data_period_ms = 0
        self.data_missing = False
        self.data_enabled = False
        if period <= 0:
            return
        self.data_camera = self.robot.getDevice(DATA_CAMERA_DEVICE)
        if self.data_camera is None:
            self.data_missing = True
            return
        if period % self.time_step != 0:
            raise ValueError(
                f'dataCameraPeriod ({period} ms) tem que ser múltiplo do '
                f'passo da simulação ({self.time_step} ms).')
        self.data_period_ms = period
        self.data_width = self.data_camera.getWidth()
        self.data_height = self.data_camera.getHeight()
        self.data_camera_info = self.make_camera_info(
            self.data_width, self.data_height, self.data_camera.getFov(),
            DATA_CAMERA_FRAME)
        self.data_frames = 0
        self.data_cost = 0.0
        self.data_next_log = DATA_CAMERA_LOG_PERIOD
        self.enable_data_camera()

    def enable_data_camera(self):
        self.data_camera.enable(self.data_period_ms)
        # Como na câmera do VSLAM: a imagem atualiza a cada período contado
        # de agora, e o tempo inteiro em ms mantém a publicação em fase.
        self.data_enable_ms = round(self.robot.getTime() * 1000.0)
        self.data_enabled = True

    def data_camera_enable_callback(self, request, response):
        if request.data == self.data_enabled:
            response.success = True
            response.message = (
                'A câmera de aquisição já estava '
                + ('ligada.' if request.data else 'desligada.'))
            return response
        if request.data:
            self.enable_data_camera()
            response.message = (
                f'Câmera de aquisição ligada; a primeira imagem sai em '
                f'{2 * self.data_period_ms} ms de simulação.')
        else:
            self.data_camera.disable()
            self.data_enabled = False
            response.message = 'Câmera de aquisição desligada.'
        response.success = True
        self.node.get_logger().info(response.message)
        return response

    @staticmethod
    def make_camera_info(width, height, fov, frame):
        # Câmera pinhole sem distorção. O FOV do Webots é o horizontal e os
        # pixels são quadrados. Centro óptico na convenção do OpenCV (centro
        # do pixel 0 na coordenada 0): (w - 1) / 2.
        focal = width / (2.0 * math.tan(fov / 2.0))
        cx = (width - 1) / 2.0
        cy = (height - 1) / 2.0
        info = CameraInfo()
        info.header.frame_id = frame
        info.width = width
        info.height = height
        info.distortion_model = 'plumb_bob'
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.k = [focal, 0.0, cx, 0.0, focal, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [focal, 0.0, cx, 0.0, 0.0, focal, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def get_motor(self, name):
        motor = self.robot.getDevice(name)
        motor.setPosition(math.inf)
        motor.setVelocity(0.0)
        return motor

    def get_sensor(self, name):
        sensor = self.robot.getDevice(name)
        sensor.enable(self.time_step)
        return sensor

    def cmd_vel_callback(self, message):
        self.linear_velocity = message.linear.x
        self.angular_velocity = message.angular.z
        self.last_cmd_time = self.robot.getTime()

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)
        if (self.last_cmd_time is not None
                and self.robot.getTime() - self.last_cmd_time
                > CMD_VEL_TIMEOUT):
            self.linear_velocity = 0.0
            self.angular_velocity = 0.0
            self.last_cmd_time = None

        separation = self.wheel_separation * self.wheel_separation_scale
        left_speed = (
            self.linear_velocity
            - self.angular_velocity * separation / 2.0
        ) / self.wheel_radius
        right_speed = (
            self.linear_velocity
            + self.angular_velocity * separation / 2.0
        ) / self.wheel_radius

        for motor in self.left_motors:
            motor.setVelocity(left_speed)

        for motor in self.right_motors:
            motor.setVelocity(right_speed)

        now = self.robot.getTime()
        stamp = Time()
        stamp.sec = int(now)
        stamp.nanosec = int((now - int(now)) * 1e9)
        self.clock_publisher.publish(Clock(clock=stamp))
        self.read_imu()
        self.update_odometry(separation, now, stamp)
        self.publish_ground_truth(stamp)
        self.publish_imu(stamp)
        self.publish_joint_states(stamp)
        if now >= self.next_scan_time:
            self.next_scan_time = now + self.lidar_period / 1000.0
            self.publish_scan(stamp)
        if self.lidar3d_period_ms > 0:
            elapsed = round(now * 1000.0) - self.lidar3d_enable_ms
            if (elapsed >= 2 * self.lidar3d_period_ms
                    and elapsed % self.lidar3d_period_ms == 0):
                self.publish_lidar3d(now, stamp)
        if self.vslam_period_ms > 0:
            elapsed = round(now * 1000.0) - self.vslam_enable_ms
            # Como no LiDAR, só depois de 2 períodos: antes da primeira
            # amostra a imagem ainda não existe.
            if (elapsed >= 2 * self.vslam_period_ms
                    and elapsed % self.vslam_period_ms == 0):
                self.publish_vslam_camera(now, stamp)
        if self.gnss_period_ms > 0:
            elapsed = round(now * 1000.0) - self.gnss_enable_ms
            if (elapsed >= 2 * self.gnss_period_ms
                    and elapsed % self.gnss_period_ms == 0):
                self.publish_gnss(stamp)
        if self.data_enabled:
            elapsed = round(now * 1000.0) - self.data_enable_ms
            if (elapsed >= 2 * self.data_period_ms
                    and elapsed % self.data_period_ms == 0):
                self.publish_data_camera(now, stamp)

    def publish_vslam_camera(self, now, stamp):
        start = time.perf_counter()
        try:
            color = self.vslam_color.getImage()
        except ValueError:
            # Ponteiro nulo: o Webots ainda não entregou imagem.
            return
        depth_pointer = self.vslam_depth.getRangeImage(data_type='buffer')
        if not color or not depth_pointer:
            return
        width = self.vslam_width
        height = self.vslam_height
        # array('B') copia os bytes de uma vez; por lista custaria vários ms.
        depth = ctypes.string_at(depth_pointer, 4 * width * height)
        if self.noise is not None:
            color = self.noise.color(color)
            depth = self.noise.depth(depth)
        color = array.array('B', color)
        depth = array.array('B', depth)

        color_message = Image()
        color_message.header.stamp = stamp
        color_message.header.frame_id = VSLAM_FRAME
        color_message.width = width
        color_message.height = height
        color_message.encoding = 'bgra8'
        color_message.step = 4 * width
        color_message.data = color

        # Profundidade planar em metros (float32); fora de [minRange,
        # maxRange] o Webots devolve +inf, que o RTAB-Map trata como inválido.
        depth_message = Image()
        depth_message.header.stamp = stamp
        depth_message.header.frame_id = VSLAM_FRAME
        depth_message.width = width
        depth_message.height = height
        depth_message.encoding = '32FC1'
        depth_message.step = 4 * width
        depth_message.data = depth

        info = self.vslam_camera_info
        info.header.stamp = stamp
        self.vslam_color_publisher.publish(color_message)
        self.vslam_color_info_publisher.publish(info)
        self.vslam_depth_publisher.publish(depth_message)
        self.vslam_depth_info_publisher.publish(info)

        self.vslam_frames += 1
        self.vslam_cost += time.perf_counter() - start
        if now >= self.vslam_next_log:
            self.vslam_next_log = now + VSLAM_LOG_PERIOD
            self.node.get_logger().info(
                f'Câmera do VSLAM: {self.vslam_frames} quadros, '
                f'{1000.0 * self.vslam_cost / self.vslam_frames:.1f} ms '
                'por quadro para ler e publicar.')
            self.vslam_frames = 0
            self.vslam_cost = 0.0

    def publish_data_camera(self, now, stamp):
        start = time.perf_counter()
        try:
            image = self.data_camera.getImage()
        except ValueError:
            # Ponteiro nulo: o Webots ainda não entregou imagem.
            return
        if not image:
            return
        message = Image()
        message.header.stamp = stamp
        message.header.frame_id = DATA_CAMERA_FRAME
        message.width = self.data_width
        message.height = self.data_height
        message.encoding = 'bgra8'
        message.step = 4 * self.data_width
        # array('B') copia os bytes de uma vez; por lista custaria vários ms.
        message.data = array.array('B', image)
        info = self.data_camera_info
        info.header.stamp = stamp
        self.data_image_publisher.publish(message)
        self.data_info_publisher.publish(info)

        self.data_frames += 1
        self.data_cost += time.perf_counter() - start
        if now >= self.data_next_log:
            self.data_next_log = now + DATA_CAMERA_LOG_PERIOD
            self.node.get_logger().info(
                f'Câmera de aquisição: {self.data_frames} quadros, '
                f'{1000.0 * self.data_cost / self.data_frames:.1f} ms '
                'por quadro para ler e publicar.')
            self.data_frames = 0
            self.data_cost = 0.0

    def publish_ground_truth(self, stamp):
        """Pose e velocidade verdadeiras do base_link no frame do mundo."""
        if self.robot_node is None:
            return
        position = self.robot_node.getPosition()
        rotation = self.robot_node.getOrientation()
        velocity = self.robot_node.getVelocity()
        if any(math.isnan(v) for v in [*position, *rotation]):
            return
        qx, qy, qz, qw = quaternion_from_matrix(rotation)
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = 'world'
        message.child_frame_id = 'base_link_gt'
        message.pose.pose.position.x = position[0]
        message.pose.pose.position.y = position[1]
        message.pose.pose.position.z = position[2]
        message.pose.pose.orientation.x = qx
        message.pose.pose.orientation.y = qy
        message.pose.pose.orientation.z = qz
        message.pose.pose.orientation.w = qw
        # O Webots dá a velocidade no frame do mundo; a Odometry pede no
        # frame do filho (base_link_gt). R^T * v.
        for twist, offset in ((message.twist.twist.linear, 0),
                              (message.twist.twist.angular, 3)):
            v = velocity[offset:offset + 3]
            twist.x = rotation[0] * v[0] + rotation[3] * v[1] + rotation[6] * v[2]
            twist.y = rotation[1] * v[0] + rotation[4] * v[1] + rotation[7] * v[2]
            twist.z = rotation[2] * v[0] + rotation[5] * v[1] + rotation[8] * v[2]
        self.ground_truth_publisher.publish(message)

    def publish_gnss(self, stamp):
        """
        /gps/fix (NavSatFix) com o erro do estado RTK e /gps/rtk_state
        (JSON: estado, satélites visíveis e travados).

        O erro (em metros, E e N) entra pela mesma projeção UTM que o Webots
        usa (geodesy.offset). Sem sinal, sai NO_FIX sem posição.
        """
        latitude, longitude, altitude = self.gnss.getValues()
        if any(math.isnan(v) for v in (latitude, longitude, altitude)):
            return
        if self.gnss_node is not None:
            antenna = np.array(self.gnss_node.getPosition())
        else:
            # Sem o nó: base_link + rotação * posição da antena no robô.
            rotation = np.array(self.robot_node.getOrientation()).reshape(3, 3)
            antenna = (np.array(self.robot_node.getPosition())
                       + rotation @ np.array(GNSS_ANTENNA_OFFSET))
        state, error, std = self.rtk.step(self.gnss_period_ms / 1000.0,
                                          antenna)
        message = NavSatFix()
        message.header.stamp = stamp
        message.header.frame_id = GNSS_FRAME
        message.status.service = GNSS_SERVICES
        if state == NONE:
            message.status.status = NavSatStatus.STATUS_NO_FIX
            message.latitude = message.longitude = math.nan
            message.altitude = math.nan
            message.position_covariance_type = (
                NavSatFix.COVARIANCE_TYPE_UNKNOWN)
        else:
            # Fixo e flutuante são RTK (correção da base); a diferença está
            # na covariância e no /gps/rtk_state, como nos drivers reais.
            message.status.status = (
                NavSatStatus.STATUS_GBAS_FIX if state in (FIX, FLOAT)
                else NavSatStatus.STATUS_FIX)
            message.latitude, message.longitude = geodesy.offset(
                latitude, longitude, float(error[0]), float(error[1]))
            message.altitude = altitude + float(error[2])
            variance = std * std
            message.position_covariance = [
                variance, 0.0, 0.0, 0.0, variance, 0.0,
                0.0, 0.0, variance * VERTICAL_FACTOR ** 2]
            message.position_covariance_type = (
                NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN)
        self.gnss_publisher.publish(message)
        self.gnss_state_publisher.publish(String(data=json.dumps({
            'estado': state, 'visiveis': self.rtk.visible,
            'travados': self.rtk.locked})))
        if state != self.gnss_state:
            if self.gnss_state is not None:
                self.node.get_logger().info(
                    f'RTK: {self.gnss_state} -> {state} '
                    f'({self.rtk.visible} satélites visíveis, '
                    f'{self.rtk.locked} travados)')
            self.gnss_state = state

    def publish_joint_states(self, stamp):
        sensors = [
            self.left_sensors[0],
            self.left_sensors[1],
            self.right_sensors[0],
            self.right_sensors[1],
        ]
        positions = [s.getValue() for s in sensors]
        if any(math.isnan(p) for p in positions):
            return
        message = JointState()
        message.header.stamp = stamp
        message.name = WHEEL_JOINTS
        message.position = positions
        self.joint_state_publisher.publish(message)

    def publish_scan(self, stamp):
        ranges = self.lidar.getRangeImage()
        if not ranges:
            return
        count = len(ranges)
        if self.lidar_angles is None:
            # Na ordem do Webots (da esquerda para a direita).
            self.lidar_angles = lidar_angles(self.lidar.getFov(), count)
        if self.lidar_check:
            self.check_lidar_geometry(
                'front_lidar', self.lidar,
                np.stack([np.cos(self.lidar_angles),
                          np.sin(self.lidar_angles),
                          np.zeros(count)], axis=-1),
                np.asarray(ranges))
        if self.noise is not None:
            ranges = self.noise.safety_lidar(ranges)
        ranges = mask_self_hits(ranges, self.lidar_angles, SAFETY_LIDAR_X,
                                SELF_BOX_X, SELF_BOX_Y)
        message = LaserScan()
        message.header.stamp = stamp
        message.header.frame_id = SAFETY_LIDAR_FRAME
        # O LaserScan vai da direita para a esquerda: ordem invertida.
        message.angle_min = float(self.lidar_angles[-1])
        message.angle_max = float(self.lidar_angles[0])
        message.angle_increment = float(
            self.lidar_angles[0] - self.lidar_angles[1])
        message.scan_time = self.lidar_period / 1000.0
        message.range_min = self.lidar.getMinRange()
        message.range_max = self.lidar.getMaxRange()
        message.ranges = ranges[::-1].tolist()
        self.scan_publisher.publish(message)

    def publish_lidar3d(self, now, stamp):
        start = time.perf_counter()
        # Ponteiro para os floats do Webots: lido de uma vez com o numpy (a
        # lista do getRangeImage custaria vários ms).
        pointer = self.lidar3d.range_image
        if not pointer:
            return
        count = self.lidar3d_layers * self.lidar3d_columns
        ranges = np.ctypeslib.as_array(pointer, shape=(count,)).copy()
        if self.lidar_check:
            self.check_lidar_geometry(
                'lidar3d', self.lidar3d, self.lidar3d_directions, ranges)
        if self.noise is not None:
            ranges = self.noise.lidar3d(ranges)
        valid = np.isfinite(ranges)
        points = (self.lidar3d_directions[valid]
                  * ranges[valid, None]).astype(np.float32)
        message = PointCloud2()
        message.header.stamp = stamp
        message.header.frame_id = LIDAR3D_FRAME
        message.height = 1
        message.width = len(points)
        message.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32,
                       count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32,
                       count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32,
                       count=1),
        ]
        message.is_bigendian = False
        message.point_step = 12
        message.row_step = 12 * len(points)
        message.is_dense = True
        message.data = array.array('B', points.tobytes())
        self.lidar3d_publisher.publish(message)
        self.lidar3d_cost += time.perf_counter() - start
        self.lidar3d_count += 1
        if now >= self.lidar3d_next_log:
            self.node.get_logger().info(
                f'LiDAR 3D: {len(points)} pontos por volta, '
                f'{1000.0 * self.lidar3d_cost / self.lidar3d_count:.1f} ms '
                'por volta no driver.')
            self.lidar3d_cost = 0.0
            self.lidar3d_count = 0
            self.lidar3d_next_log = now + LIDAR3D_LOG_PERIOD

    def check_lidar_geometry(self, name, lidar, directions, ranges):
        """Compara os raios calculados com a nuvem do Webots (uma vez)."""
        cloud = lidar.getPointCloud()
        if not cloud:
            return
        webots = np.array([[p.x, p.y, p.z] for p in cloud])
        ours = directions * np.asarray(ranges)[:, None]
        valid = np.all(np.isfinite(webots), axis=1) & np.all(
            np.isfinite(ours), axis=1)
        if not valid.any():
            return
        error = np.abs(webots[valid] - ours[valid]).max()
        self.node.get_logger().info(
            f'Checagem do {name}: {int(valid.sum())} pontos, diferença '
            f'máxima de {error:.4f} m entre os raios calculados e a nuvem do '
            f'Webots. Primeiros: Webots {webots[valid][:3].round(3).tolist()}'
            f', calculados {ours[valid][:3].round(3).tolist()}.')
        if name == 'lidar3d':
            self.lidar_check = False

    def read_imu(self):
        """Lê a IMU uma vez por passo e aplica o ruído (self.imu_reading)."""
        self.imu_reading = None
        if self.imu is None:
            return
        q = self.imu.getQuaternion()
        yaw = self.imu.getRollPitchYaw()[2]
        w = self.gyro.getValues() if self.gyro is not None else None
        a = (self.accelerometer.getValues()
             if self.accelerometer is not None else None)
        # Como os encoders, os sensores podem dar NaN antes da 1a amostra.
        if any(math.isnan(v) for v in [*q, yaw, *(w or []), *(a or [])]):
            return
        if self.noise is not None:
            imu = self.noise.imu
            imu.update(self.time_step / 1000.0, w, a)
            q = imu.orientation(q)
            w = imu.gyro
            a = imu.accel
            yaw += imu.yaw_error
        self.imu_reading = (q, yaw, w, a)

    def publish_imu(self, stamp):
        if self.imu_reading is None:
            return
        q, _, w, a = self.imu_reading
        message = Imu()
        message.header.stamp = stamp
        message.header.frame_id = 'imu_link'
        # O Webots devolve o quaternion como (x, y, z, w).
        message.orientation.x = q[0]
        message.orientation.y = q[1]
        message.orientation.z = q[2]
        message.orientation.w = q[3]
        message.orientation_covariance[0] = IMU_ORIENTATION_VARIANCE
        message.orientation_covariance[4] = IMU_ORIENTATION_VARIANCE
        message.orientation_covariance[8] = IMU_ORIENTATION_VARIANCE
        if w is not None:
            message.angular_velocity.x = w[0]
            message.angular_velocity.y = w[1]
            message.angular_velocity.z = w[2]
            for i in (0, 4, 8):
                message.angular_velocity_covariance[i] = IMU_GYRO_VARIANCE
        else:
            # -1 no primeiro elemento: "este campo não existe".
            message.angular_velocity_covariance[0] = -1.0
        if a is not None:
            message.linear_acceleration.x = a[0]
            message.linear_acceleration.y = a[1]
            message.linear_acceleration.z = a[2]
            for i in (0, 4, 8):
                message.linear_acceleration_covariance[i] = IMU_ACCEL_VARIANCE
        else:
            message.linear_acceleration_covariance[0] = -1.0
        self.imu_publisher.publish(message)

    def read_imu_yaw(self):
        if self.imu_reading is None:
            return None
        yaw = self.imu_reading[1]
        if self.imu_yaw_offset is None:
            self.imu_yaw_offset = yaw
        yaw -= self.imu_yaw_offset
        return math.atan2(math.sin(yaw), math.cos(yaw))

    def update_odometry(self, separation, now, stamp):
        left = sum(s.getValue() for s in self.left_sensors) / 2.0
        right = sum(s.getValue() for s in self.right_sensors) / 2.0

        # Os sensores retornam NaN no primeiro passo.
        if math.isnan(left) or math.isnan(right):
            return
        if self.noise is not None:
            left = self.noise.wheels.measure('left', left)
            right = self.noise.wheels.measure('right', right)
        if self.last_left is None:
            self.last_left = left
            self.last_right = right
            self.last_time = now
            return

        radius = self.wheel_radius * self.wheel_radius_scale
        d_left = (left - self.last_left) * radius
        d_right = (right - self.last_right) * radius
        dt = now - self.last_time
        self.last_left = left
        self.last_right = right
        self.last_time = now

        d_center = (d_left + d_right) / 2.0
        d_yaw = (d_right - d_left) / separation
        self.publish_wheel_odometry(d_center, d_yaw, dt, stamp)
        if not self.publish_odom:
            return
        imu_yaw = self.read_imu_yaw()
        if imu_yaw is not None:
            d_yaw = math.atan2(
                math.sin(imu_yaw - self.yaw), math.cos(imu_yaw - self.yaw))
        mid_yaw = self.yaw + d_yaw / 2.0
        self.x += d_center * math.cos(mid_yaw)
        self.y += d_center * math.sin(mid_yaw)
        self.yaw = math.atan2(
            math.sin(self.yaw + d_yaw), math.cos(self.yaw + d_yaw))

        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        if dt > 0.0:
            odom.twist.twist.linear.x = d_center / dt
            odom.twist.twist.angular.z = d_yaw / dt
        odom.pose.covariance[0] = 0.01
        odom.pose.covariance[7] = 0.01
        odom.pose.covariance[35] = 0.05
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[35] = 0.05
        self.odom_publisher.publish(odom)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(transform)

    def publish_wheel_odometry(self, d_center, d_yaw, dt, stamp):
        mid_yaw = self.wheel_yaw + d_yaw / 2.0
        self.wheel_x += d_center * math.cos(mid_yaw)
        self.wheel_y += d_center * math.sin(mid_yaw)
        self.wheel_yaw = math.atan2(
            math.sin(self.wheel_yaw + d_yaw), math.cos(self.wheel_yaw + d_yaw))

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.wheel_x
        odom.pose.pose.position.y = self.wheel_y
        odom.pose.pose.orientation.z = math.sin(self.wheel_yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.wheel_yaw / 2.0)
        v = d_center / dt if dt > 0.0 else 0.0
        w = d_yaw / dt if dt > 0.0 else 0.0
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        # O EKF usa só vx e vy daqui. vy = 0 é a restrição de que o robô não
        # anda de lado; a variância diz quanto ele pode derrapar. O giro das
        # rodas erra muito (skid-steer derrapa), por isso a variância alta em
        # wz. A pose fica com variância fixa: o EKF não a usa.
        std_vx = WHEEL_STD_FLOOR + WHEEL_VX_STD_PER_SPEED * abs(v)
        std_vy = (WHEEL_STD_FLOOR + WHEEL_VY_STD_PER_SPEED * abs(v)
                  + WHEEL_VY_STD_PER_TURN * abs(w))
        odom.pose.covariance[0] = 0.01
        odom.pose.covariance[7] = 0.01
        odom.pose.covariance[35] = 0.5
        odom.twist.covariance[0] = std_vx ** 2
        odom.twist.covariance[7] = std_vy ** 2
        odom.twist.covariance[35] = 0.5
        self.wheel_odom_publisher.publish(odom)
