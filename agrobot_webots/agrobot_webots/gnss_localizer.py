"""
GNSS RTK -> posição do robô no frame map, para o EKF global (gps:=true).

Faz o papel do navsat_transform_node do robot_localization, com duas
diferenças que o Agrobot pede:

1. Rumo inicial pelo próprio GNSS. O navsat_transform precisa do rumo do robô
   em relação ao norte (bússola ou duas antenas) para alinhar o GNSS com o
   map. O Agrobot não tem magnetômetro (no campo ele sofre com motores, cercas
   e implementos) nem duas antenas. Como num receptor de antena única, o rumo
   sai do trajeto: os primeiros align_distance metros com RTK fixo, em UTM,
   são casados com a mesma trajetória na odometria (frame odom, que nasce na
   pose inicial, como o map). O ajuste rígido 2D (Kabsch) dá a rotação
   UTM -> map, com a translação presa aos fixos da partida (onde o map
   nasce). Até lá o EKF global anda só com a odometria.
2. Braço de alavanca com a inclinação. A antena fica 0,88 m acima do
   base_link: numa encosta de 5% ela sai ~4 cm de cima dele, mais que o erro
   do RTK. A posição do base_link desconta R(roll, pitch, yaw) * braço, com
   roll e pitch da IMU e o yaw do EKF global.

UTM como o navsat_transform e como o Webots (geodesy.py): no mundo simulado o
UTM é exatamente o plano do Webots, sem fator de escala para corrigir.

Tópicos:
    /gps/fix        (sensor_msgs/NavSatFix)  entrada, do agrobot_driver
    /imu/data       (sensor_msgs/Imu)        entrada: roll e pitch
    /odometry/gps   (nav_msgs/Odometry)      entrada: yaw do EKF global
    /gps/odometry   (nav_msgs/Odometry)      saída: x, y do base_link em map
                                              com a covariância do receptor
TF: odom -> gnss_link (alinhamento) e base_link -> gnss_link (braço).
"""

import json
import math

from agrobot_webots import geodesy
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, qos_profile_sensor_data, QoSProfile)
from rclpy.time import Time
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

# Variância das componentes que o EKF não usa (z, orientação).
UNUSED_VARIANCE = 1e6
# O TF do odom no carimbo do fixo chega um pouco depois do fixo (o EKF local
# roda a 30 Hz): os fixos do alinhamento esperam até isto (s de simulação).
TF_WAIT = 1.0
# Fixos a menos disto (m, no odom) do primeiro fixam a origem do alinhamento:
# o map nasce ali. Um erro de escala da odometria (raio das rodas) só entra
# na rotação, pouco, e não desloca a origem.
ANCHOR_RADIUS = 0.05


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def roll_pitch_of(q):
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                      1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    return roll, pitch


class GnssLocalizer(Node):

    def __init__(self):
        super().__init__('gnss_localizer')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('antenna_frame', 'gnss_link')
        # Alinhamento: distância percorrida com RTK fixo (m), sigma máximo
        # declarado de um fixo usado (m) e resíduo máximo aceito (m).
        self.declare_parameter('align_distance', 8.0)
        self.declare_parameter('align_max_std', 0.05)
        self.declare_parameter('align_max_rms', 0.10)
        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.antenna_frame = self.get_parameter('antenna_frame').value
        self.align_distance = float(
            self.get_parameter('align_distance').value)
        self.align_max_std = float(self.get_parameter('align_max_std').value)
        self.align_max_rms = float(self.get_parameter('align_max_rms').value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.lever = None       # base_link -> antena (x, y, z)
        self.roll_pitch = (0.0, 0.0)
        self.ekf_yaw = None
        self.zone = None
        self.datum = None       # UTM do primeiro fixo (números pequenos)
        self.pairs = []         # (UTM antena, odom base, yaw odom, roll, pitch)
        self.pending = []       # fixos esperando o TF: (carimbo, UTM, roll, pitch)
        self.alignment = None   # (theta, tx, ty): UTM - datum -> map

        self.create_subscription(NavSatFix, '/gps/fix', self.fix_callback, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_callback,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/gps',
                                 self.ekf_callback, 10)
        self.publisher = self.create_publisher(Odometry, '/gps/odometry', 10)
        # Resultado do alinhamento (latched), para o log e para quem grava.
        self.alignment_publisher = self.create_publisher(
            String, '/gps/alignment',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.1, self.process_pending)
        self.get_logger().info(
            f'Esperando {self.align_distance:.0f} m com RTK fixo para alinhar '
            'o GNSS com o mapa (rumo pelo trajeto).')

    # Entradas -------------------------------------------------------------

    def imu_callback(self, message):
        self.roll_pitch = roll_pitch_of(message.orientation)

    def ekf_callback(self, message):
        self.ekf_yaw = yaw_of(message.pose.pose.orientation)

    def lookup(self, parent, child, stamp=None):
        try:
            t = self.tf_buffer.lookup_transform(
                parent, child, stamp if stamp is not None else Time())
        except TransformException:
            return None
        return t.transform

    def lever_arm(self):
        if self.lever is None:
            t = self.lookup(self.base_frame, self.antenna_frame)
            if t is not None:
                self.lever = (t.translation.x, t.translation.y,
                              t.translation.z)
        return self.lever

    def fix_callback(self, message):
        if (message.status.status < NavSatStatus.STATUS_FIX
                or math.isnan(message.latitude)):
            return
        lever = self.lever_arm()
        if lever is None:
            return
        if self.zone is None:
            self.zone = geodesy.utm_zone(message.longitude)
        east, north, _ = geodesy.to_utm(message.latitude, message.longitude,
                                        self.zone)
        if self.datum is None:
            self.datum = (east, north)
        g = (east - self.datum[0], north - self.datum[1])
        variance = max(message.position_covariance[0],
                       message.position_covariance[4])
        if self.alignment is None:
            if math.sqrt(variance) <= self.align_max_std:
                self.pending.append((Time.from_msg(message.header.stamp), g,
                                     self.roll_pitch))
            return
        self.publish(message, g, lever)

    # Alinhamento ----------------------------------------------------------

    def process_pending(self):
        """Casa os fixos que esperam com o odom no mesmo carimbo."""
        now = self.get_clock().now()
        while self.pending and self.alignment is None:
            stamp, g, (roll, pitch) = self.pending[0]
            t = self.lookup(self.odom_frame, self.base_frame, stamp)
            if t is None:
                if (now - stamp).nanoseconds * 1e-9 < TF_WAIT:
                    return          # o TF desse carimbo ainda pode chegar
                self.pending.pop(0)
                continue
            self.pending.pop(0)
            self.pairs.append((g, (t.translation.x, t.translation.y),
                               yaw_of(t.rotation), roll, pitch))
            self.try_align()
        if self.alignment is not None:
            self.pending = []

    def try_align(self):
        lever = self.lever
        first = self.pairs[0][1]
        spread = max(math.hypot(p[1][0] - first[0], p[1][1] - first[1])
                     for p in self.pairs)
        if spread < self.align_distance:
            return
        # 1a passada sem o braço (o rumo em UTM ainda não é conhecido);
        # 2a com o braço, usando o rumo da 1a.
        theta = 0.0
        for use_lever in (False, True):
            source = []
            for gp, _, yaw, roll, pitch in self.pairs:
                dx, dy = ((0.0, 0.0) if not use_lever else
                          geodesy.lever_arm_offset(roll, pitch,
                                                   yaw - theta, lever))
                # Antena -> base_link, ainda em UTM (yaw em UTM = yaw - theta).
                source.append((gp[0] - dx, gp[1] - dy))
            # Âncora: os fixos com o robô ainda na partida (a menos de
            # ANCHOR_RADIUS do primeiro ponto do odom), em média.
            anchored = [i for i, p in enumerate(self.pairs)
                        if math.hypot(p[1][0] - first[0], p[1][1] - first[1])
                        < ANCHOR_RADIUS]
            anchor = (
                tuple(sum(source[i][k] for i in anchored) / len(anchored)
                      for k in (0, 1)),
                tuple(sum(self.pairs[i][1][k] for i in anchored)
                      / len(anchored) for k in (0, 1)))
            theta, tx, ty, rms = geodesy.fit_rigid_2d(
                source, [p[1] for p in self.pairs], anchor)
        if rms > self.align_max_rms:
            self.get_logger().warn(
                f'Alinhamento GNSS recusado: resíduo de {rms:.2f} m em '
                f'{len(self.pairs)} pontos (máximo {self.align_max_rms} m). '
                'Recomeçando.')
            self.pairs = []
            return
        self.alignment = (theta, tx, ty)
        # Rumo do eixo x do map em relação ao leste (convergência do UTM
        # incluída): o que uma bússola ou duas antenas teriam dado.
        heading = math.degrees(-theta)
        info = {'n_pontos': len(self.pairs), 'residuo_m': round(rms, 4),
                'rumo_map_x_graus_do_leste': round(heading, 3),
                'fuso_utm': self.zone,
                'datum_utm': [round(v, 3) for v in self.datum]}
        self.alignment_publisher.publish(String(data=json.dumps(info)))
        self.get_logger().info(
            f'GNSS alinhado com o mapa em {len(self.pairs)} pontos: resíduo '
            f'{rms * 100:.1f} cm, eixo x do map a {heading:.2f} graus do '
            'leste (UTM). A partir de agora o EKF global recebe o GNSS.')
        self.pairs = []

    # Saída ----------------------------------------------------------------

    def current_yaw(self):
        """Yaw do robô no map: o do EKF global, ou o do TF."""
        if self.ekf_yaw is not None:
            return self.ekf_yaw
        for parent in (self.map_frame, self.odom_frame):
            t = self.lookup(parent, self.base_frame)
            if t is not None:
                return yaw_of(t.rotation)
        return None

    def publish(self, message, g, lever):
        yaw = self.current_yaw()
        if yaw is None:
            return
        theta, tx, ty = self.alignment
        c, s = math.cos(theta), math.sin(theta)
        ax = c * g[0] - s * g[1] + tx
        ay = s * g[0] + c * g[1] + ty
        roll, pitch = self.roll_pitch
        dx, dy = geodesy.lever_arm_offset(roll, pitch, yaw, lever)
        odom = Odometry()
        odom.header.stamp = message.header.stamp
        odom.header.frame_id = self.map_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = ax - dx
        odom.pose.pose.position.y = ay - dy
        odom.pose.pose.orientation.w = 1.0
        # Covariância E/N do receptor girada para o map.
        cov = message.position_covariance
        vee, ven, vnn = cov[0], cov[1], cov[4]
        cxx = c * c * vee - 2 * c * s * ven + s * s * vnn
        cyy = s * s * vee + 2 * c * s * ven + c * c * vnn
        cxy = c * s * (vee - vnn) + (c * c - s * s) * ven
        pose_cov = [0.0] * 36
        pose_cov[0], pose_cov[1], pose_cov[6], pose_cov[7] = cxx, cxy, cxy, cyy
        for i in (14, 21, 28, 35):
            pose_cov[i] = UNUSED_VARIANCE
        odom.pose.covariance = pose_cov
        self.publisher.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = GnssLocalizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
