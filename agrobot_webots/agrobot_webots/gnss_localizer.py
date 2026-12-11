"""
GNSS RTK -> posição do robô no frame map, para o EKF global (gps:=true).

Faz o papel do navsat_transform_node do robot_localization, com estas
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
2. Yaw do odom. Sem bússola, o EKF global só integraria o giroscópio, e o
   viés dele deriva o yaw do map (12 graus em 10 min no olival, o bastante
   para o Nav2 não chegar ao waypoint). O rumo pelo trajeto também não
   serve: na encosta o robô escorrega de lado (1 a 2 graus entre o rumo e
   o yaw no olival). Então o yaw do EKF local (/odom: giroscópio corrigido
   pelas fileiras, row_heading) é repassado em /gps/yaw, no frame map e com
   o mesmo carimbo: o map nasce no odom, a rotação entre os dois é zero e o
   GNSS corrige só a posição. Repassar cada mensagem, e não ler o TF na hora
   do fixo, importa: um yaw atrasado de 30 ms, girando no lugar a 1 rad/s,
   gira o map ~2 graus, e o waypoint a 11 m da partida pula ~0,4 m no odom
   (o robô não fechava o waypoint).
3. map -> odom só de translação (mode owner, só GNSS: vslam:=false).
   Com o yaw do map igual ao do odom, a rotação entre os dois é zero; o
   map -> odom do robot_localization ainda balançava ~0,5 grau a cada giro
   no lugar (o yaw do EKF e o TF do odom em instantes um pouco diferentes),
   e com o odom a 20+ m da origem isso move ~0,2 m o waypoint que o Nav2
   transforma com um TF de 1 s atrás: o robô passava do waypoint e ficava
   girando. Aqui o map -> odom é a diferença das posições do /odometry/gps
   e do /odom no mesmo carimbo (interpolado), sem rotação.
4. Fusão com o VSLAM (mode fusion, gps_fusion:=true). O RTAB-Map publica
   map_vslam -> odom (a correção dele) e este nó publica map -> map_vslam:
   a correção do mapa do VSLAM pelo GNSS. É um filtro de Kalman de 2
   estados (o deslocamento entre os dois mapas, um passeio aleatório com
   FUSION_DRIFT m/sqrt(s), a deriva do VSLAM) atualizado por cada fixo com a
   covariância do receptor: fixo (1,5 cm) puxa o VSLAM para o GNSS;
   flutuante (0,5 m) quase não mexe; sem fixo, o deslocamento fica parado e
   o VSLAM segue sozinho sob a copa. O alinhamento usa o trajeto do VSLAM
   (map_vslam) em vez do odom: o rumo do VSLAM nos primeiros metros é melhor
   que o das rodas.
Nos dois modos com TF, a transformada sai a 20 Hz com carimbo TF_FUTURE s
à frente, como o RTAB-Map faz com o map -> odom dele: quem procura o TF no
instante do odom mais novo o encontra sem extrapolar.
5. Braço de alavanca com a inclinação. A antena fica 0,88 m acima do
   base_link: numa encosta de 5% ela sai ~4 cm de cima dele, mais que o erro
   do RTK. A posição do base_link desconta R(roll, pitch, yaw) * braço, com
   roll e pitch da IMU e o yaw do odom.

UTM como o navsat_transform e como o Webots (geodesy.py): no mundo simulado o
UTM é exatamente o plano do Webots, sem fator de escala para corrigir.

Tópicos:
    /gps/fix        (sensor_msgs/NavSatFix)  entrada, do agrobot_driver
    /imu/data       (sensor_msgs/Imu)        entrada: roll e pitch
    /odom           (nav_msgs/Odometry)      entrada: yaw do EKF local
    /odometry/gps   (nav_msgs/Odometry)      entrada: EKF global (mode owner,
                                              para o map -> odom)
    /gps/odometry   (nav_msgs/Odometry)      saída: x, y do base_link em map
                                              com a covariância do receptor
    /gps/yaw        (nav_msgs/Odometry)      saída: o yaw do /odom no map
TF: odom (ou map_vslam) -> base_link (alinhamento) e base_link -> gnss_link
(braço); publica map -> odom (owner) ou map -> map_vslam (fusion).
"""

from collections import deque
import json
import math

from agrobot_webots import geodesy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, qos_profile_sensor_data, QoSProfile)
from rclpy.time import Time
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import String
from tf2_ros import (Buffer, TransformBroadcaster, TransformException,
                     TransformListener)

# Variância das componentes que o EKF não usa (z, orientação).
UNUSED_VARIANCE = 1e6
# O TF do odom no carimbo do fixo chega um pouco depois do fixo (o EKF local
# roda a 30 Hz): os fixos do alinhamento esperam até isto (s de simulação).
TF_WAIT = 1.0
# Fixos a menos disto (m, no odom) do primeiro fixam a origem do alinhamento:
# o map nasce ali. Um erro de escala da odometria (raio das rodas) só entra
# na rotação, pouco, e não desloca a origem.
ANCHOR_RADIUS = 0.05
# Sigma do yaw repassado em /gps/yaw (rad): apertado, para o yaw do map ser
# o do odom (ver config/ekf_gps.yaml). As fileiras seguram o do odom a ~0,5
# grau da verdade no olival.
YAW_STD = math.radians(0.2)
# TF publicado à frente do relógio (s) e a que taxa (s).
TF_FUTURE = 0.1
TF_PERIOD = 0.05
# Deriva do mapa do VSLAM (m/sqrt(s)): ~0,5 m em 8 min no olival.
FUSION_DRIFT = 0.025
MODES = ('compare', 'owner', 'fusion')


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
        # declarado de um fixo usado (m) e resíduo máximo aceito (m). O
        # resíduo inclui o erro de escala das rodas (a âncora não o absorve):
        # na plantação, sem calibração, deu 0,10 m em 8 m, e com 0,10 de
        # máximo o alinhamento só saiu no fim da missão. 0,25 m ainda pega o
        # que importa (fixo errado, par trocado).
        self.declare_parameter('align_distance', 8.0)
        self.declare_parameter('align_max_std', 0.05)
        self.declare_parameter('align_max_rms', 0.25)
        # compare: só /gps/odometry e o EKF global, sem TF (VSLAM dono);
        # owner: map -> odom (só GNSS); fusion: map -> map_vslam.
        self.declare_parameter('mode', 'compare')
        self.declare_parameter('vslam_frame', 'map_vslam')
        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.antenna_frame = self.get_parameter('antenna_frame').value
        self.align_distance = float(
            self.get_parameter('align_distance').value)
        self.align_max_std = float(self.get_parameter('align_max_std').value)
        self.align_max_rms = float(self.get_parameter('align_max_rms').value)
        self.mode = self.get_parameter('mode').value
        if self.mode not in MODES:
            raise ValueError(f'mode {self.mode}: use um de {MODES}.')
        self.vslam_frame = self.get_parameter('vslam_frame').value
        # Frame cujo trajeto é casado com o GNSS no alinhamento.
        self.reference_frame = (self.vslam_frame if self.mode == 'fusion'
                                else self.odom_frame)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.lever = None       # base_link -> antena (x, y, z)
        self.roll_pitch = (0.0, 0.0)
        self.odom_yaw = None
        self.odom_history = deque(maxlen=90)    # (ns, x, y) do /odom, ~3 s
        self.zone = None
        self.datum = None       # UTM do primeiro fixo (números pequenos)
        self.pairs = []         # (UTM antena, base no odom/map_vslam, yaw, roll, pitch)
        self.pending = []       # fixos esperando o TF: (carimbo, UTM, roll, pitch)
        self.alignment = None   # (theta, tx, ty): UTM - datum -> map
        self.tf_translation = (0.0, 0.0)   # map -> odom ou map -> map_vslam
        # Fusão: deslocamento map_vslam -> map, variância por eixo, carimbo.
        self.fusion_pending = []
        self.offset = [0.0, 0.0]
        self.offset_var = [0.0, 0.0]
        self.offset_stamp = None
        self.fusion_count = {'fixo': 0, 'outros': 0}

        self.create_subscription(NavSatFix, '/gps/fix', self.fix_callback, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_callback,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.publisher = self.create_publisher(Odometry, '/gps/odometry', 10)
        self.yaw_publisher = self.create_publisher(Odometry, '/gps/yaw', 10)
        if self.mode != 'compare':
            self.tf_broadcaster = TransformBroadcaster(self)
            self.create_timer(TF_PERIOD, self.publish_tf)
        if self.mode == 'owner':
            self.create_subscription(Odometry, '/odometry/gps',
                                     self.global_callback, 10)
        if self.mode == 'fusion':
            self.create_timer(60.0, self.log_fusion)
        # Resultado do alinhamento (latched), para o log e para quem grava.
        self.alignment_publisher = self.create_publisher(
            String, '/gps/alignment',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.1, self.process_pending)
        self.get_logger().info(
            f'Esperando {self.align_distance:.0f} m com RTK fixo para alinhar '
            f'o GNSS com o mapa (rumo pelo trajeto no {self.reference_frame}).'
            f' Modo: {self.mode}.')

    # Entradas -------------------------------------------------------------

    def imu_callback(self, message):
        self.roll_pitch = roll_pitch_of(message.orientation)

    def odom_callback(self, message):
        """Repassa o yaw do EKF local no frame map (ver o cabeçalho)."""
        q = message.pose.pose.orientation
        self.odom_yaw = yaw_of(q)
        p = message.pose.pose.position
        self.odom_history.append(
            (Time.from_msg(message.header.stamp).nanoseconds, p.x, p.y))
        out = Odometry()
        out.header.stamp = message.header.stamp
        out.header.frame_id = self.map_frame
        out.child_frame_id = self.base_frame
        out.pose.pose.orientation.z = math.sin(self.odom_yaw / 2.0)
        out.pose.pose.orientation.w = math.cos(self.odom_yaw / 2.0)
        cov = [0.0] * 36
        for i in (0, 7, 14, 21, 28):
            cov[i] = UNUSED_VARIANCE
        cov[35] = YAW_STD * YAW_STD
        out.pose.covariance = cov
        self.yaw_publisher.publish(out)

    def odom_at(self, ns):
        """Posição do /odom no instante ns, interpolada (ou None)."""
        history = self.odom_history
        for k in range(len(history) - 1, 0, -1):
            t0, x0, y0 = history[k - 1]
            t1, x1, y1 = history[k]
            if t0 <= ns <= t1:
                f = 0.0 if t1 == t0 else (ns - t0) / (t1 - t0)
                return x0 + f * (x1 - x0), y0 + f * (y1 - y0)
        if history and abs(history[-1][0] - ns) < 5e7:  # 50 ms
            return history[-1][1], history[-1][2]
        return None

    def global_callback(self, message):
        """map -> odom só de translação (ver o cabeçalho)."""
        odom = self.odom_at(Time.from_msg(message.header.stamp).nanoseconds)
        if odom is None:
            return
        p = message.pose.pose.position
        self.tf_translation = (p.x - odom[0], p.y - odom[1])

    def publish_tf(self):
        """map -> odom (owner) ou map -> map_vslam (fusion), à frente."""
        stamp = self.get_clock().now() + Duration(seconds=TF_FUTURE)
        t = TransformStamped()
        t.header.stamp = stamp.to_msg()
        t.header.frame_id = self.map_frame
        t.child_frame_id = (self.odom_frame if self.mode == 'owner'
                            else self.vslam_frame)
        t.transform.translation.x = self.tf_translation[0]
        t.transform.translation.y = self.tf_translation[1]
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)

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
            # A deriva do VSLAM conta desde a partida (os mapas nascem juntos).
            self.offset_stamp = Time.from_msg(message.header.stamp)
        g = (east - self.datum[0], north - self.datum[1])
        variance = max(message.position_covariance[0],
                       message.position_covariance[4])
        if self.alignment is None:
            if math.sqrt(variance) <= self.align_max_std:
                self.pending.append((Time.from_msg(message.header.stamp), g,
                                     self.roll_pitch))
            return
        if self.mode == 'fusion':
            self.fusion_pending.append(
                (Time.from_msg(message.header.stamp), g, self.roll_pitch,
                 variance, message.status.status))
        self.publish(message, g, lever)

    # Alinhamento ----------------------------------------------------------

    def process_pending(self):
        """Casa os fixos que esperam com o odom no mesmo carimbo."""
        now = self.get_clock().now()
        self.process_fusion(now)
        while self.pending and self.alignment is None:
            stamp, g, (roll, pitch) = self.pending[0]
            t = self.lookup(self.reference_frame, self.base_frame, stamp)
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

    # Fusão com o VSLAM ---------------------------------------------------

    def process_fusion(self, now):
        """Kalman do deslocamento map_vslam -> map com cada fixo."""
        while self.fusion_pending:
            stamp, g, (roll, pitch), variance, status = self.fusion_pending[0]
            t = self.lookup(self.vslam_frame, self.base_frame, stamp)
            if t is None:
                if (now - stamp).nanoseconds * 1e-9 < TF_WAIT:
                    return
                self.fusion_pending.pop(0)
                continue
            self.fusion_pending.pop(0)
            theta, tx, ty = self.alignment
            c, s = math.cos(theta), math.sin(theta)
            yaw = yaw_of(t.rotation)
            dx, dy = geodesy.lever_arm_offset(roll, pitch, yaw, self.lever)
            gx = c * g[0] - s * g[1] + tx - dx
            gy = s * g[0] + c * g[1] + ty - dy
            z = (gx - t.translation.x, gy - t.translation.y)
            if self.offset_stamp is not None:
                dt = max(0.0, (stamp - self.offset_stamp).nanoseconds * 1e-9)
                for k in (0, 1):
                    self.offset_var[k] += FUSION_DRIFT ** 2 * dt
            for k in (0, 1):
                gain = self.offset_var[k] / (self.offset_var[k] + variance)
                self.offset[k] += gain * (z[k] - self.offset[k])
                self.offset_var[k] *= (1.0 - gain)
            self.offset_stamp = stamp
            self.tf_translation = tuple(self.offset)
            key = ('fixo' if math.sqrt(variance) <= self.align_max_std
                   else 'outros')
            self.fusion_count[key] += 1

    def log_fusion(self):
        if self.alignment is None:
            return
        self.get_logger().info(
            'Fusão GNSS + VSLAM: o GNSS desloca o mapa do VSLAM em '
            f'({self.offset[0]:+.2f}, {self.offset[1]:+.2f}) m, sigma '
            f'{math.sqrt(max(self.offset_var)) * 100:.1f} cm; fixos usados: '
            f'{self.fusion_count["fixo"]} RTK fixo, '
            f'{self.fusion_count["outros"]} flutuante/autônomo.')

    # Saída ----------------------------------------------------------------

    def publish(self, message, g, lever):
        # Yaw do odom = yaw no map (o map nasce no odom; ver o cabeçalho).
        yaw = self.odom_yaw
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
