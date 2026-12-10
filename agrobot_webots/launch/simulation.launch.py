import os
import re
import shutil
import tempfile
import time

import yaml

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown, matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
from ament_index_python.packages import get_package_share_directory
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController


ODOM_FROM_DRIVER = re.escape('<publishOdom>true</publishOdom>')
ODOM_FROM_EKF = '<publishOdom>false</publishOdom>'
# Qualquer período (o URDF pode ter outro múltiplo de 32 ms).
CAMERA_ON = r'<vslamCameraPeriod>\s*\d+\s*</vslamCameraPeriod>'
CAMERA_OFF = '<vslamCameraPeriod>0</vslamCameraPeriod>'
DATA_CAMERA_ON = r'<dataCameraPeriod>\s*\d+\s*</dataCameraPeriod>'
DATA_CAMERA_OFF = '<dataCameraPeriod>0</dataCameraPeriod>'
NOISE_ON = re.escape('<sensorNoise>true</sensorNoise>')
NOISE_OFF = '<sensorNoise>false</sensorNoise>'
NOISE_SEED = r'<noiseSeed>\s*\d+\s*</noiseSeed>'
LIDAR3D_ON = r'<lidar3dPeriod>\s*\d+\s*</lidar3dPeriod>'
LIDAR3D_OFF = '<lidar3dPeriod>0</lidar3dPeriod>'
WHEEL_SCALE = r'<wheelRadiusScale>[^<]*</wheelRadiusScale>'
GNSS_PERIOD = r'<gnssPeriod>\s*\d+\s*</gnssPeriod>'
# Receptor GNSS RTK com gps:=true: ~5 Hz (6 passos de 32 ms).
GNSS_ON = '<gnssPeriod>192</gnssPeriod>'
GNSS_DEGRADATION_ON = re.escape('<gnssDegradation>true</gnssDegradation>')
GNSS_DEGRADATION_OFF = '<gnssDegradation>false</gnssDegradation>'
# Mundos com referência geográfica (WorldInfo.gpsReference) para o GNSS.
GNSS_WORLDS = ('plantation_field', 'olive_grove')
# Frame do mapa do RTAB-Map na fusão com o GNSS (gps_fusion:=true).
VSLAM_FUSION_FRAME = 'map_vslam'

# Camada de segurança (safety:=true): tudo o que comanda o robô (Nav2,
# cmd_vel_mux) publica em /cmd_vel_raw, e só o collision_monitor publica no
# /cmd_vel do driver.
CMD_VEL_RAW = 'cmd_vel_raw'
# Camada de segurança: limite de velocidade e depois a parada.
SAFETY_NODES = ('collision_monitor_limit', 'collision_monitor')
# Nuvem do LiDAR 3D com o scan de segurança junto, para o RTAB-Map.
LIDAR_MERGED = '/lidar3d/merged'


def driver_urdf(robot_description, ekf, camera, data_camera=False,
                noise=True, noise_seed=0, lidar3d=True, wheel_scale=1.0,
                gnss=False, gnss_degradation=True):
    """
    Caminho do URDF para o driver, com as trocas pedidas no launch.

    Com ekf, o driver não publica /odom; sem camera, não liga a câmera do
    VSLAM, e sem data_camera, não liga a de aquisição de dados (o Webots
    também deixa de renderizá-las); sem lidar3d, nem o LiDAR 3D. Sem
    noise, os sensores ficam ideais;
    noise_seed > 0 repete o ruído de uma rodada. wheel_scale: raio efetivo /
    nominal na odometria das rodas (calibração). gnss liga o receptor GNSS
    RTK; gnss_degradation False tira as copas do caminho dos satélites.
    """
    replacements = []
    if gnss:
        replacements.append((GNSS_PERIOD, GNSS_ON))
        if not gnss_degradation:
            replacements.append((GNSS_DEGRADATION_ON, GNSS_DEGRADATION_OFF))
    if wheel_scale != 1.0:
        replacements.append(
            (WHEEL_SCALE,
             f'<wheelRadiusScale>{wheel_scale:.6f}</wheelRadiusScale>'))
    if not noise:
        replacements.append((NOISE_ON, NOISE_OFF))
    if noise_seed > 0:
        replacements.append(
            (NOISE_SEED, f'<noiseSeed>{noise_seed}</noiseSeed>'))
    if ekf:
        replacements.append((ODOM_FROM_DRIVER, ODOM_FROM_EKF))
    if not camera:
        replacements.append((CAMERA_ON, CAMERA_OFF))
    if not data_camera:
        replacements.append((DATA_CAMERA_ON, DATA_CAMERA_OFF))
    if not lidar3d:
        replacements.append((LIDAR3D_ON, LIDAR3D_OFF))
    if not replacements:
        return robot_description
    with open(robot_description) as urdf_file:
        content = urdf_file.read()
    for pattern, new in replacements:
        content, count = re.subn(pattern, new, content)
        if count == 0:
            raise RuntimeError(
                f'{pattern} não encontrado em {robot_description}')
    path = os.path.join(tempfile.gettempdir(), 'agrobot_webots_driver.urdf')
    with open(path, 'w') as urdf_file:
        urdf_file.write(content)
    return path


VSLAM_CAMERA = [
    ('rgb/image', '/vslam_camera/color/image_raw'),
    ('rgb/camera_info', '/vslam_camera/color/camera_info'),
    ('depth/image', '/vslam_camera/aligned_depth_to_color/image_raw'),
]


def project_dir():
    """
    Pasta do projeto (o repositório). Tudo o que os nós gravam fica em
    dados/ dentro dela (data_dir()).

    Com colcon build --symlink-install este arquivo é um link para o fonte, e
    o realpath cai no repositório. Sem o link, cai no install/ do workspace;
    então vale a pasta que tem o install/ (no uso normal, o próprio
    repositório). Se nada disso achar, ~/.ros.
    """
    here = os.path.dirname(os.path.realpath(__file__))
    parents = []
    while True:
        parents.append(here)
        parent = os.path.dirname(here)
        if parent == here:
            break
        here = parent
    for folder in parents:
        if os.path.isfile(
                os.path.join(folder, 'agrobot_webots', 'package.xml')):
            return folder
    for folder in parents:
        if os.path.isdir(os.path.join(folder, 'install')):
            return folder
    return os.path.join(os.path.expanduser('~'), '.ros')


def data_dir(*parts):
    """
    dados/ na raiz do projeto, fora do git: missions/ (CSVs das missões),
    fotos/ (câmera de aquisição) e vslam/ (bancos do RTAB-Map).
    """
    return os.path.join(project_dir(), 'dados', *parts)


def flag(context, name):
    return LaunchConfiguration(name).perform(context).lower() == 'true'


def noise_seed(context):
    value = LaunchConfiguration('noise_seed').perform(context).strip()
    if not value.isdigit():
        raise RuntimeError(
            f'noise_seed:={value} tem que ser um inteiro >= 0 '
            '(0 = semente nova).')
    return int(value)


def world_key(context):
    """
    Nome do mundo sem .wbt (olive_grove, plantation_field, ...).

    Os mundos do teste de pessoa (<mundo>_pessoa.wbt, gerados pelo
    teste_pessoa.py) são o mesmo mundo com um Pedestrian: usam a configuração
    do mundo de origem (rtabmap_<mundo>.yaml, calibração, correção lateral).
    """
    world = os.path.basename(
        LaunchConfiguration('world_name').perform(context))
    return os.path.splitext(world)[0].removesuffix('_pessoa')


def wheel_calibration(context):
    """
    Calibração das rodas e do escorregamento deste mundo e deste robô.

    config/wheel_calibration.yaml, por mundo e por semente do ruído (no
    simulador a semente faz o papel do robô: o raio de cada pneu e o offset
    da IMU saem dela), ou 'ideal' com sensor_noise:=false. Vazio quando não
    há calibração (semente sorteada ou mundo sem entrada).
    """
    path = os.path.join(get_package_share_directory('agrobot_webots'),
                        'config', 'wheel_calibration.yaml')
    if not os.path.isfile(path):
        return {}
    with open(path) as handle:
        table = (yaml.safe_load(handle) or {}).get(world_key(context)) or {}
    if not flag(context, 'sensor_noise'):
        return table.get('ideal') or {}
    return table.get(noise_seed(context)) or {}


def wheel_scale(context):
    """Raio efetivo / nominal: wheel_radius_scale ou a calibração (auto)."""
    value = LaunchConfiguration('wheel_radius_scale').perform(context).strip()
    if value == 'auto':
        return float(wheel_calibration(context).get('wheel_radius_scale', 1.0))
    return float(value)


LATERAL_MODES = ('none', 'imu', 'rows')
# lateral_correction:=auto: no olival, imu (o melhor nos casos 4 e 5, 5
# sementes: caso 4 com ATE de 0,41 m, contra 0,91 sem correção e 0,67 com
# rows, cujas medidas erram 0,2 a 0,4 m onde as oliveiras saem da grade;
# caso 5 empatado com sem correção, 0,63 m, e rows pior, 0,86); nos outros
# mundos, none. Sem calibração para a semente, cai para none.
LATERAL_AUTO = {'olive_grove': 'imu'}


def lateral_mode(context):
    """Correção lateral do EKF: 'none', 'imu' (slope_slip) ou 'rows'."""
    mode = LaunchConfiguration('lateral_correction').perform(
        context).strip().lower()
    if mode == 'auto':
        mode = LATERAL_AUTO.get(world_key(context), 'none')
        if mode == 'imu' and 'slope_slip_gain' not in wheel_calibration(
                context):
            mode = 'none'
    if mode in ('', 'false'):
        mode = 'none'
    if mode not in LATERAL_MODES:
        raise RuntimeError(
            f'lateral_correction:={mode} não existe; use auto, none, imu '
            'ou rows.')
    if not flag(context, 'ekf'):
        return 'none'
    return mode


TELEOP_MODES = ('joy', 'keyboard')


def teleop_mode(context):
    """'joy', 'keyboard' ou '' (sem teleoperação)."""
    mode = LaunchConfiguration('teleop').perform(context).strip().lower()
    if mode in ('', 'false', 'none'):
        return ''
    if mode not in TELEOP_MODES:
        raise RuntimeError(
            f'teleop:={mode} não existe; use teleop:=joy ou teleop:=keyboard.')
    return mode


def mux_on(context):
    """cmd_vel_mux entre o Nav2 e o driver: com teleop ou a interface web."""
    return bool(teleop_mode(context)) or flag(context, 'operator')


def command_topic(context):
    """Tópico em que o Nav2 ou o cmd_vel_mux mandam o comando final."""
    return CMD_VEL_RAW if flag(context, 'safety') else 'cmd_vel'


def slip_check_on(context):
    """Checagem de patinagem: pedida e com o EKF e a câmera ligados."""
    return (flag(context, 'slip_check') and flag(context, 'ekf')
            and flag(context, 'camera'))


def gps_on(context):
    """
    Receptor GNSS RTK e EKF global (gps:=true, o padrão: é um dos sensores
    principais). Precisa do EKF local (o alinhamento usa o odom) e de um
    mundo com referência geográfica: na arena (legado) ou com ekf:=false ele
    fica desligado, com um aviso no start_gps.
    """
    return (flag(context, 'gps') and flag(context, 'ekf')
            and world_key(context) in GNSS_WORLDS)


def gps_fusion_on(context):
    """GNSS + VSLAM fundidos (gps_fusion:=true): precisa dos dois ligados."""
    if not flag(context, 'gps_fusion'):
        return False
    if not (gps_on(context) and flag(context, 'vslam')):
        raise RuntimeError(
            'gps_fusion:=true precisa do GNSS (gps:=true, ekf:=true, '
            'plantation_field ou olive_grove) e do VSLAM (vslam:=true).')
    return True


def gps_owns_map(context):
    """
    O GNSS (gnss_localizer, com a posição do EKF global) publica map -> odom
    só quando nenhum SLAM publica:
    com vslam:=true (o padrão) o dono é o RTAB-Map e o GNSS fica para
    comparação; com slam:=true, o slam_toolbox.
    """
    return (gps_on(context) and not flag(context, 'vslam')
            and not flag(context, 'slam'))


def rgbd_sync_node(config):
    """Junta cor, profundidade e camera_info em /rtabmap/rgbd_image."""
    return Node(
        package='rtabmap_sync',
        executable='rgbd_sync',
        name='rgbd_sync',
        namespace='rtabmap',
        output='screen',
        parameters=[config, {'use_sim_time': True}],
        remappings=VSLAM_CAMERA,
    )


def vslam_db_path(context):
    """
    Caminho do banco do RTAB-Map (o mapa).

    vslam_db vazio: dados/vslam/<mundo>.db. Um nome sem pasta
    (vslam_db:=olival_mapa1) fica em dados/vslam/, com .db no fim se faltar.
    Com pasta, é o caminho do arquivo.
    """
    value = LaunchConfiguration('vslam_db').perform(context).strip()
    if not value:
        # world_name: o WebotsLauncher troca 'world' por uma cópia temporária.
        world = LaunchConfiguration('world_name').perform(context)
        value = os.path.splitext(os.path.basename(world))[0]
    if os.sep in value or '/' in value:
        return os.path.abspath(os.path.expanduser(value))
    if not value.endswith('.db'):
        value += '.db'
    return data_dir('vslam', value)


def map_name(context):
    """Nome do mapa em uso (o do banco, sem .db), ou '' sem VSLAM."""
    if not flag(context, 'vslam'):
        return ''
    return os.path.splitext(os.path.basename(vslam_db_path(context)))[0]


def backup_old_map(path):
    """
    O mapeamento começa com o banco vazio. Se já existe um mapa com esse
    nome, ele é renomeado para <nome>_<data>.db (a data do arquivo), em vez
    de apagado.
    """
    if not os.path.isfile(path):
        return None
    stamp = time.strftime(
        '%Y%m%d-%H%M%S', time.localtime(os.path.getmtime(path)))
    root, ext = os.path.splitext(path)
    backup = f'{root}_{stamp}{ext}'
    os.replace(path, backup)
    return backup


def vslam_database(context):
    """
    Banco do RTAB-Map e se ele é de mapeamento.

    O mapeamento começa num banco vazio (o mapa anterior com o mesmo nome vira
    um backup); a localização roda numa cópia, para o mapa salvo não mudar.
    """
    path = vslam_db_path(context)
    if not flag(context, 'vslam_localization'):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        return path, True
    if not os.path.isfile(path):
        raise RuntimeError(
            f'vslam_localization:=true precisa de um mapa salvo, e {path} '
            'não existe. Rode antes com vslam:=true.')
    copy = os.path.join(tempfile.gettempdir(), 'agrobot_vslam_localization.db')
    shutil.copyfile(path, copy)
    return copy, False


def generate_launch_description():
    webots_share = get_package_share_directory('agrobot_webots')
    # Arquivo em worlds/ (world:=plantation_field.wbt para a plantação).
    world_path = PathJoinSubstitution([
        webots_share,
        'worlds',
        LaunchConfiguration('world'),
    ])

    webots = WebotsLauncher(
        world=world_path,
        output='screen',
    )

    description_share = get_package_share_directory('agrobot_description')
    robot_description = os.path.join(
        description_share,
        'urdf',
        'agrobot.urdf',
    )
    with open(robot_description) as urdf_file:
        robot_description_content = urdf_file.read()

    def start_driver(context):
        ekf = LaunchConfiguration('ekf').perform(context).lower() == 'true'
        camera = (
            LaunchConfiguration('camera').perform(context).lower() == 'true')
        return [WebotsController(
            robot_name='agrobot',
            parameters=[
                {'robot_description':
                    driver_urdf(robot_description, ekf, camera,
                                flag(context, 'data_camera'),
                                flag(context, 'sensor_noise'),
                                noise_seed(context),
                                flag(context, 'lidar3d'),
                                wheel_scale(context),
                                gps_on(context),
                                flag(context, 'gps_degradation'))},
                {'use_sim_time': True},
            ],
            output='screen',
        )]

    agrobot_driver = OpaqueFunction(function=start_driver)

    # Rodas + IMU -> /odom e TF odom -> base_link (no lugar do driver). Com
    # a checagem de patinagem, as rodas chegam pelo wheel_slip_monitor.
    def row_heading_on(context):
        # Precisa do LiDAR 3D (a nuvem) e do EKF (quem funde a medida).
        value = LaunchConfiguration('row_heading').perform(context).strip()
        if value == 'auto':
            # Ligado onde faz falta: no olival a ida pela entrelinha de 65 m
            # não tem com que fechar laço e o yaw do giroscópio deriva. Na
            # plantação o VSLAM já segura o yaw (fileiras de 9 m e
            # entrelinhas a 1,8 m), e no caso 2 o rumo pelas fileiras não
            # melhorou (yaw 0,6 -> 1,0 grau rms numa rodada).
            world = os.path.basename(
                LaunchConfiguration('world_name').perform(context))
            on = world.startswith('olive_grove')
        else:
            on = value.lower() in ('true', '1', 'yes')
        return on and flag(context, 'ekf') and flag(context, 'lidar3d')

    def ekf_wheels(context):
        """
        Tópico das rodas que os EKFs usam: depois da checagem de patinagem
        e da correção da encosta, quando ligadas.
        """
        if lateral_mode(context) == 'imu':
            return '/wheel/odom_slope'
        if slip_check_on(context):
            return '/wheel/odom_checked'
        return '/wheel/odom'

    def start_ekf(context):
        if not flag(context, 'ekf'):
            return []
        parameters = [
            os.path.join(webots_share, 'config', 'ekf.yaml'),
            {'use_sim_time': True},
        ]
        wheels = ('/wheel/odom_checked' if slip_check_on(context)
                  else '/wheel/odom')
        nodes = []
        lateral = lateral_mode(context)
        if lateral == 'imu':
            # Escorregamento encosta abaixo pela inclinação da IMU
            # (slope_slip.py): vy das rodas += ganho * sin(roll - offset) *
            # |vx|, com o ganho e o offset da calibração.
            calibration = wheel_calibration(context)
            if 'slope_slip_gain' not in calibration:
                raise RuntimeError(
                    'lateral_correction:=imu precisa do ganho do '
                    'escorregamento em config/wheel_calibration.yaml para '
                    'este mundo e esta semente (rode o wheel_calibration).')
            nodes.append(Node(
                package='agrobot_webots',
                executable='slope_slip',
                name='slope_slip',
                output='screen',
                parameters=[{
                    'input_topic': wheels,
                    'output_topic': '/wheel/odom_slope',
                    'gain': float(calibration['slope_slip_gain']),
                    'roll_offset_deg': float(
                        calibration.get('roll_offset_deg', 0.0)),
                    'use_sim_time': True,
                }],
            ))
            wheels = '/wheel/odom_slope'
        parameters.append({'odom0': wheels})
        if lateral == 'rows' and not row_heading_on(context):
            raise RuntimeError(
                'lateral_correction:=rows precisa do rumo pelas fileiras '
                '(row_heading, ekf:=true e lidar3d:=true).')
        if row_heading_on(context):
            # Rumo pelas fileiras (row_heading.py): o yaw absoluto vem do
            # ângulo das fileiras no LiDAR 3D, e o IMU fica só com a
            # velocidade de giro. O yaw do IMU deriva e não volta (sem
            # magnetômetro); com os dois, o EKF ficaria entre a medida das
            # fileiras e a deriva.
            parameters.insert(1, os.path.join(
                webots_share, 'config', 'ekf_row_heading.yaml'))
            if lateral == 'rows':
                # Posição lateral pelas fileiras: /row_heading/position.
                parameters.insert(2, os.path.join(
                    webots_share, 'config', 'ekf_row_position.yaml'))
            nodes.append(Node(
                package='agrobot_webots',
                executable='row_heading',
                name='row_heading',
                output='screen',
                parameters=[{'use_sim_time': True,
                             'lateral': lateral == 'rows'}],
            ))
        return nodes + [Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=parameters,
            remappings=[('odometry/filtered', '/odom')],
        )]

    ekf_node = OpaqueFunction(function=start_ekf)

    # Receptor GNSS RTK (gps:=true): o gnss_localizer alinha o GNSS com o map
    # (rumo pelo trajeto) e o EKF global (config/ekf_gps.yaml) funde rodas,
    # GNSS e o yaw do odom em /odometry/gps. Com o VSLAM ligado ninguém do
    # GNSS publica TF (o RTAB-Map é o dono de map -> odom) e ele fica para
    # comparação; sem VSLAM nem SLAM, o gnss_localizer publica map -> odom
    # (só translação) com a posição do EKF global.
    def start_gps(context):
        if not gps_on(context):
            if flag(context, 'gps'):
                return [LogInfo(msg=(
                    'GNSS RTK desligado: precisa de ekf:=true e de um mundo '
                    'com referência geográfica (plantation_field ou '
                    'olive_grove).'))]
            return []
        owner = gps_owns_map(context)
        fusion = gps_fusion_on(context)
        if owner:
            mode = 'owner'
            message = ('GNSS RTK: só GNSS. O gnss_localizer publica '
                       'map -> odom, da posição do EKF global (sem VSLAM).')
        elif fusion:
            mode = 'fusion'
            message = ('GNSS RTK + VSLAM: o RTAB-Map publica '
                       f'{VSLAM_FUSION_FRAME} -> odom e o gnss_localizer '
                       f'map -> {VSLAM_FUSION_FRAME}, a correção do VSLAM '
                       'pelo GNSS.')
        else:
            mode = 'compare'
            message = ('GNSS RTK para comparação: map -> odom continua do '
                       + ('RTAB-Map' if flag(context, 'vslam')
                          else 'slam_toolbox')
                       + '; a estimativa com GNSS sai em /odometry/gps.')
        return [
            LogInfo(msg=message),
            Node(
                package='agrobot_webots',
                executable='gnss_localizer',
                name='gnss_localizer',
                output='screen',
                parameters=[{'use_sim_time': True, 'mode': mode,
                             'vslam_frame': VSLAM_FUSION_FRAME}],
            ),
            Node(
                package='robot_localization',
                executable='ekf_node',
                name='ekf_gps_node',
                output='screen',
                parameters=[
                    os.path.join(webots_share, 'config', 'ekf_gps.yaml'),
                    {'use_sim_time': True,
                     'odom0': ekf_wheels(context)},
                ],
                remappings=[
                    ('odometry/filtered', '/odometry/gps'),
                    ('set_pose', '/ekf_gps_node/set_pose'),
                    ('enable', '/ekf_gps_node/enable'),
                    ('reset', '/ekf_gps_node/reset'),
                    ('toggle', '/ekf_gps_node/toggle'),
                ],
            ),
        ]

    gps = OpaqueFunction(function=start_gps)

    # Checagem de patinagem: a odometria visual da câmera RGB-D
    # (rgbd_odometry do RTAB-Map, em /vo/odom) é comparada com as rodas pelo
    # wheel_slip_monitor. Quando discordam (robô preso com as rodas girando,
    # ou arrastado com elas paradas), o EKF recebe a velocidade da câmera no
    # lugar da das rodas. Só com ekf:=true e camera:=true.
    def start_slip_check(context):
        if not slip_check_on(context):
            return []
        config = os.path.join(webots_share, 'config', 'rtabmap.yaml')
        nodes = []
        if not flag(context, 'vslam'):
            # Com vslam:=true o rgbd_sync já sobe no start_vslam.
            nodes.append(rgbd_sync_node(config))
        nodes += [
            Node(
                package='rtabmap_odom',
                executable='rgbd_odometry',
                name='rgbd_odometry',
                namespace='rtabmap',
                output='screen',
                parameters=[config, {'use_sim_time': True}],
                remappings=[('odom', '/vo/odom')],
            ),
            Node(
                package='agrobot_webots',
                executable='wheel_slip_monitor',
                output='screen',
                parameters=[{'use_sim_time': True}],
            ),
        ]
        return nodes

    slip_check = OpaqueFunction(function=start_slip_check)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_content,
            'use_sim_time': True,
        }],
    )

    # SLAM com o LiDAR: /map, map -> odom e /pose (com covariância do scan
    # matching). O nó é lifecycle: o launch o configura e ativa.
    def start_slam(context):
        if not flag(context, 'slam'):
            return []
        vslam_on = flag(context, 'vslam')
        slam_parameters = [
            os.path.join(webots_share, 'config', 'slam_toolbox.yaml'),
            {'use_sim_time': True},
        ]
        if vslam_on:
            # Com vslam:=true o dono de map -> odom é o RTAB-Map. O
            # slam_toolbox continua, para comparação: sem TF, com o mapa em
            # /slam_toolbox/map e num frame (slam_map) que não existe no TF.
            slam_parameters.append({
                'transform_publish_period': 0.0,
                'map_frame': 'slam_map',
                'map_name': '/slam_toolbox/map',
            })
        slam_toolbox = LifecycleNode(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            namespace='',
            output='screen',
            parameters=slam_parameters,
        )
        slam_configure = EmitEvent(
            event=ChangeState(
                lifecycle_node_matcher=matches_action(slam_toolbox),
                transition_id=Transition.TRANSITION_CONFIGURE,
            ),
        )
        slam_activate = RegisterEventHandler(
            OnStateTransition(
                target_lifecycle_node=slam_toolbox,
                start_state='configuring',
                goal_state='inactive',
                entities=[EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(slam_toolbox),
                    transition_id=Transition.TRANSITION_ACTIVATE,
                ))],
            ),
        )
        actions = [slam_toolbox, slam_configure, slam_activate]
        if vslam_on:
            # A elipse no frame map vem do /pose do slam_toolbox, que com o
            # VSLAM fica em slam_map. Ela volta, com a pose do RTAB-Map, numa
            # etapa seguinte.
            return actions
        # Rodas + IMU + pose do slam_toolbox -> /odometry/map (a elipse no
        # frame map). Os serviços ganham prefixo para não colidir com o
        # ekf_filter_node.
        actions.append(Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_map_node',
            output='screen',
            parameters=[
                os.path.join(webots_share, 'config', 'ekf_map.yaml'),
                {'use_sim_time': True},
            ],
            remappings=[
                ('odometry/filtered', '/odometry/map'),
                ('set_pose', '/ekf_map_node/set_pose'),
                ('enable', '/ekf_map_node/enable'),
                ('reset', '/ekf_map_node/reset'),
                ('toggle', '/ekf_map_node/toggle'),
            ],
        ))
        return actions

    slam = OpaqueFunction(function=start_slam)

    # VSLAM com a câmera RGB-D: o rgbd_sync junta cor, profundidade e
    # camera_info numa mensagem só, e o rtabmap publica map -> odom, lendo a
    # odometria do TF odom -> base_link (do EKF).
    def start_vslam(context):
        if not flag(context, 'vslam'):
            return []
        if not flag(context, 'ekf'):
            raise RuntimeError(
                'vslam:=true (o padrão) precisa de ekf:=true: o RTAB-Map usa '
                'a odometria do EKF. Sem o EKF, passe também vslam:=false.')
        if not flag(context, 'camera'):
            raise RuntimeError(
                'vslam:=true (o padrão) precisa da câmera (camera:=true). Sem '
                'a câmera, passe também vslam:=false.')
        if not flag(context, 'lidar3d'):
            raise RuntimeError(
                'vslam:=true (o padrão) precisa do LiDAR 3D (lidar3d:=true): '
                'o RTAB-Map usa a nuvem dele no ICP e na grade. Sem ele, '
                'passe também vslam:=false.')
        database, mapping = vslam_database(context)
        actions = []
        if mapping:
            backup = backup_old_map(database)
            if backup:
                actions.append(LogInfo(msg=(
                    f'Já havia um mapa em {database}; ele foi guardado como '
                    f'{backup}.')))
        config = os.path.join(webots_share, 'config', 'rtabmap.yaml')
        # Ajustes de um mundo (config/rtabmap_<mundo>.yaml), por cima do
        # rtabmap.yaml: no olival, a correção máxima do ICP e a busca por
        # proximidade sem limite no grafo (ver o arquivo).
        world_config = os.path.join(
            webots_share, 'config', f'rtabmap_{world_key(context)}.yaml')
        world_configs = [world_config] if os.path.isfile(world_config) else []
        if world_configs:
            actions.append(LogInfo(msg=(
                f'RTAB-Map com os ajustes do mundo: {world_config}')))
        rtabmap_parameters = {
            'database_path': database,
            'delete_db_on_start': mapping,
            'Mem/IncrementalMemory': 'true' if mapping else 'false',
            'Mem/InitWMWithAllNodes': 'false' if mapping else 'true',
        }
        # Grade conferida (stable_map.py): o próprio nó monta /rtabmap/map
        # com os dados do rtabmap, comparando cada passada com o mapa que já
        # existe. A grade do rtabmap vai para /rtabmap/map_rtabmap (só é
        # montada se alguém a assina, para comparar).
        stable = flag(context, 'stable_map')
        rtabmap_remappings = [('scan_cloud', LIDAR_MERGED)]
        if stable:
            rtabmap_remappings.append(('map', 'map_rtabmap'))
        if gps_fusion_on(context):
            # Fusão com o GNSS: o RTAB-Map publica o mapa dele num frame
            # próprio, e o gnss_localizer põe o map do GNSS acima dele.
            rtabmap_parameters['map_frame_id'] = VSLAM_FUSION_FRAME
        if not mapping:
            # O robô nasce no mesmo lugar do mundo que no mapeamento, isto é,
            # no primeiro nó do mapa. Sem isso, a localização começaria onde
            # o mapeamento terminou.
            rtabmap_parameters['RGBD/StartAtOrigin'] = 'true'
        rtabmap = Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            namespace='rtabmap',
            output='screen',
            parameters=[config] + world_configs + [
                rtabmap_parameters, {'use_sim_time': True}],
            remappings=rtabmap_remappings,
            # O rtabmap grava o mapa no banco ao fechar, e num mapa grande
            # isso passa dos 5 s que o launch espera antes de matá-lo.
            sigterm_timeout='120',
        )
        # O scan de segurança junto da nuvem 3D (lidar_merge.py): sem ele, os
        # obstáculos baixos perto do robô somem da grade.
        merge = Node(
            package='agrobot_webots',
            executable='lidar_merge',
            name='lidar_merge',
            output='screen',
            parameters=[{'use_sim_time': True,
                         'output_topic': LIDAR_MERGED}],
        )
        nodes = actions + [rgbd_sync_node(config), merge, rtabmap]
        if stable:
            nodes.append(Node(
                package='agrobot_webots',
                executable='stable_map',
                name='stable_map',
                output='screen',
                # Na fusão, a grade fica no frame do mapa do RTAB-Map.
                parameters=[config, {
                    'use_sim_time': True,
                    'frame_id': (VSLAM_FUSION_FRAME if gps_fusion_on(context)
                                 else 'map')}],
            ))
        if mapping:
            def map_saved(event, context):
                if not os.path.isfile(database):
                    return [LogInfo(msg=(
                        f'O rtabmap fechou, mas {database} não existe: o '
                        'mapa não foi salvo.'))]
                size = os.path.getsize(database) / 1e6
                return [LogInfo(msg=(
                    f'Mapa salvo em {database} ({size:.1f} MB). Para usá-lo: '
                    'vslam_localization:=true vslam_db:='
                    f'{os.path.splitext(os.path.basename(database))[0]}'))]
            nodes.append(RegisterEventHandler(OnProcessExit(
                target_action=rtabmap, on_exit=map_saved)))
        if flag(context, 'rtabmap_viz'):
            nodes.append(Node(
                package='rtabmap_viz',
                executable='rtabmap_viz',
                name='rtabmap_viz',
                namespace='rtabmap',
                output='screen',
                parameters=[config, {'use_sim_time': True}],
                remappings=[('scan_cloud', LIDAR_MERGED)],
            ))
        return nodes

    vslam = OpaqueFunction(function=start_vslam)

    def global_frame(context):
        # Com SLAM (slam_toolbox ou RTAB-Map) ou o GNSS existe map -> odom e
        # o Nav2 planeja em map; sem, em odom.
        mapped = (flag(context, 'slam') or flag(context, 'vslam')
                  or gps_on(context))
        return 'map' if mapped else 'odom'

    def goal_tolerance(context):
        # (xy em m, yaw em rad) da chegada a um waypoint. Quando o GNSS
        # corrige o map (só GNSS, vslam:=false, ou a fusão, gps_fusion:=true):
        # 0,3 m e qualquer rumo, em vez de 0,15 m e 0,3 rad. Ao girar no
        # lugar na encosta do olival o robô escorrega 0,1 a 0,3 m de verdade;
        # o GNSS mostra o escorregamento (o VSLAM sozinho e as rodas quase
        # não), o robô sai da tolerância no meio do giro para o rumo do
        # waypoint e o Regulated Pure Pursuit alterna entre girar para o rumo
        # e voltar ao ponto, sem fechar o waypoint. Sem exigir o rumo, o
        # waypoint fecha ao chegar e o giro fica para o começo do trecho
        # seguinte, onde o escorregamento não atrapalha.
        gnss_owner = (gps_on(context) and not flag(context, 'vslam')
                      and not flag(context, 'slam'))
        if gnss_owner or gps_fusion_on(context):
            return 0.3, 3.2
        return 0.15, 0.3

    def start_navigation(context):
        # Com teleop (ou a interface web), o Nav2 manda para o cmd_vel_mux, e
        # não direto ao driver; sem, direto à camada de segurança.
        cmd_vel_out = ('cmd_vel_nav_out' if mux_on(context)
                       else command_topic(context))
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(webots_share, 'launch', 'navigation.launch.py')),
            launch_arguments={
                'global_frame': global_frame(context),
                'cmd_vel_out': cmd_vel_out,
                'xy_goal_tolerance': str(goal_tolerance(context)[0]),
                'yaw_goal_tolerance': str(goal_tolerance(context)[1]),
            }.items(),
            condition=IfCondition(LaunchConfiguration('nav')),
        )]

    navigation = OpaqueFunction(function=start_navigation)

    # Teleoperação (teleop:=joy ou teleop:=keyboard): o operador manda em
    # /cmd_vel_teleop e o cmd_vel_mux junta com o Nav2, com prioridade para o
    # operador. É o modo do mapeamento manual com o RTAB-Map e de tomar o
    # controle no meio de uma missão.
    def start_teleop(context):
        mode = teleop_mode(context)
        if not mux_on(context):
            return []
        nodes = [Node(
            package='agrobot_webots',
            executable='cmd_vel_mux',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'output_topic': '/' + command_topic(context),
            }],
        )]
        if mode == 'joy':
            config = os.path.join(webots_share, 'config', 'teleop_joy.yaml')
            nodes += [
                Node(
                    package='joy',
                    executable='game_controller_node',
                    name='joy_node',
                    output='screen',
                    parameters=[config],
                ),
                Node(
                    package='teleop_twist_joy',
                    executable='teleop_node',
                    name='teleop_twist_joy_node',
                    output='screen',
                    parameters=[config],
                    remappings=[('cmd_vel', '/cmd_vel_teleop')],
                ),
            ]
        elif mode == 'keyboard':
            # O teclado precisa de um terminal; o launch não tem um.
            nodes.append(LogInfo(msg=(
                'teleop:=keyboard: rode num outro terminal '
                '"ros2 run agrobot_webots teleop_keyboard".')))
        return nodes

    teleop = OpaqueFunction(function=start_teleop)

    # Camada de segurança (safety:=true): o collision_monitor do Nav2 com o
    # LiDAR de segurança (/scan) fica entre todos os comandos e as rodas,
    # com ou sem Nav2 (config/collision_monitor.yaml). O nó é lifecycle e
    # tem um lifecycle_manager próprio, para não depender do Nav2.
    def start_safety(context):
        if not flag(context, 'safety'):
            return [LogInfo(msg=(
                'safety:=false: SEM a camada de segurança; o Nav2 e o '
                'operador mandam direto nas rodas.'))]
        config = os.path.join(webots_share, 'config', 'collision_monitor.yaml')
        # Dois em série (config/collision_monitor.yaml): o 1º limita a
        # velocidade perto de obstáculos e o 2º para, com a zona escolhida
        # pela velocidade já limitada.
        monitors = [
            Node(
                package='nav2_collision_monitor',
                executable='collision_monitor',
                name=name,
                output='screen',
                parameters=[config, {'use_sim_time': True}],
            )
            for name in SAFETY_NODES
        ]
        return monitors + [
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_safety',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'autostart': True,
                    'node_names': list(SAFETY_NODES),
                }],
            ),
        ]

    safety = OpaqueFunction(function=start_safety)

    def run_label(context):
        # Rótulo do modo nos nomes dos arquivos (CSVs das missões e pasta
        # das fotos): ekf, ekf+slam, ekf+vslam, ekf+vslam-loc, ...
        modes = [m for m in ('ekf', 'slam', 'vslam') if flag(context, m)]
        if slip_check_on(context):
            # EKF com a checagem de patinagem pela odometria visual.
            modes[modes.index('ekf')] = 'ekf-vo'
        if row_heading_on(context):
            # Yaw do EKF pelo rumo das fileiras (row_heading.py).
            modes[0] += '-rumo'
        if modes and modes[0].startswith('ekf'):
            if wheel_scale(context) != 1.0:
                # Raio das rodas calibrado (wheel_radius_scale).
                modes[0] += '-cal'
            # Correção lateral: inclinação da IMU ou posição pelas fileiras.
            modes[0] += {'imu': '-incl', 'rows': '-lat'}.get(
                lateral_mode(context), '')
        if 'vslam' in modes and flag(context, 'vslam_localization'):
            # Localização num mapa salvo: outro rótulo nos CSVs, para não
            # misturar com as rodadas de mapeamento. Hífen, e não '_', porque
            # o summarize_missions.py separa caso, modo e data por '_'.
            modes[modes.index('vslam')] = 'vslam-loc'
        if gps_on(context):
            # GNSS RTK; '-ceu' sem as copas obstruindo (gps_degradation:=
            # false).
            gps_mode = 'gps-fusao' if gps_fusion_on(context) else 'gps'
            modes.append(gps_mode if flag(context, 'gps_degradation')
                         else gps_mode + '-ceu')
        label = '+'.join(modes) or 'odom'
        # Rodadas com sensores ideais (como as anteriores ao ruído) não se
        # misturam com as novas nos resumos.
        if not flag(context, 'sensor_noise'):
            label += '-ideal'
        return label

    def start_mission(context):
        # waypoints:=caso2_plantacao_ida_volta (config/waypoints/) ou um
        # caminho para um .yaml; waypoints:=rviz para clicar os waypoints no
        # RViz (Publish Point). Vazio: sem missão.
        name = LaunchConfiguration('waypoints').perform(context)
        if not name and not flag(context, 'operator'):
            return []
        if name in ('rviz', ''):
            # Sem arquivo: a lista vem dos cliques no RViz ou da página.
            path = ''
        else:
            path = name if os.path.isfile(name) else os.path.join(
                webots_share, 'config', 'waypoints',
                name if name.endswith('.yaml') else name + '.yaml')
            if not os.path.isfile(path):
                raise RuntimeError(
                    f'Arquivo de waypoints não encontrado: {path}')
        return [Node(
            package='agrobot_webots',
            executable='waypoint_mission',
            output='screen',
            parameters=[{
                'waypoints_file': path,
                'frame': global_frame(context),
                'run_label': run_label(context),
                'world': LaunchConfiguration('world_name').perform(context),
                'map': map_name(context),
                'output_dir': data_dir('missions'),
                # Câmera de aquisição e gravação das fotos só durante a
                # missão, com o mesmo prefixo dos CSVs.
                'data_camera': (flag(context, 'data_camera')
                                and flag(context, 'data_record')),
                # Recusa waypoints onde o robô não cabe ou não gira. Com
                # VSLAM, na grade do RTAB-Map (todo o mapa já visto; com
                # vslam_localization, o mapa salvo inteiro); sem ele, no
                # costmap global (só 24 x 24 m em volta do robô).
                'check_waypoints': flag(context, 'waypoint_check'),
                'check_map_topic': ('/rtabmap/map' if flag(context, 'vslam')
                                    else '/global_costmap/costmap'),
                'check_occupied': 65 if flag(context, 'vslam') else 100,
                # Grava o GNSS (estado RTK, posição e EKF global) nos CSVs.
                'gps': gps_on(context),
                'gps_fusion': gps_fusion_on(context),
                'vslam_frame': VSLAM_FUSION_FRAME,
                'use_sim_time': True,
            }],
        )]

    mission = OpaqueFunction(function=start_mission)

    def start_wheel_calibration(context):
        # Rodada de calibração das rodas e do escorregamento
        # (wheel_calibration.py): grava dados/calibracao/<mundo>_semente<N>.
        if not flag(context, 'wheel_calibration'):
            return []
        seed = (noise_seed(context) if flag(context, 'sensor_noise')
                else 'ideal')
        return [Node(
            package='agrobot_webots',
            executable='wheel_calibration',
            name='wheel_calibration',
            output='screen',
            parameters=[{
                'output_file': data_dir(
                    'calibracao', f'{world_key(context)}_semente{seed}.yaml'),
                'use_sim_time': True,
            }],
        )]

    calibration_node = OpaqueFunction(function=start_wheel_calibration)

    def start_recorder(context):
        # Grava as fotos da câmera de aquisição com a pose estimada e a
        # verdadeira de cada uma (data_recorder.py). Sobe junto com a câmera
        # (data_camera:=true); data_record:=false só mostra as imagens.
        if not (flag(context, 'data_camera') and flag(context, 'data_record')):
            return []
        parameters = {
            'frame': global_frame(context),
            'run_label': run_label(context),
            'world': LaunchConfiguration('world_name').perform(context),
            'min_distance': float(
                LaunchConfiguration('data_min_distance').perform(context)),
            # Com missão, grava só durante ela (o waypoint_mission avisa o
            # início e o fim); sem missão, grava a execução inteira.
            # A interface web sempre sobe o waypoint_mission.
            'wait_for_mission': bool(
                LaunchConfiguration('waypoints').perform(context)
                or flag(context, 'operator')),
            # Latitude/longitude da antena em cada foto.
            'gps': gps_on(context),
            'use_sim_time': True,
        }
        parameters['output_dir'] = (
            LaunchConfiguration('data_dir').perform(context)
            or data_dir('fotos'))
        return [Node(
            package='agrobot_webots',
            executable='data_recorder',
            output='screen',
            parameters=[parameters],
        )]

    recorder = OpaqueFunction(function=start_recorder)

    # Interface web do operador (operator:=true): rosbridge (WebSocket), o
    # operator_bridge (mapa, pose, câmeras em mensagens leves) e o servidor
    # HTTP da página. A página manda o joystick para o cmd_vel_mux e as
    # missões para o waypoint_mission.
    def start_operator(context):
        if not flag(context, 'operator'):
            return []
        vslam_on = flag(context, 'vslam')
        rosbridge_port = int(
            LaunchConfiguration('rosbridge_port').perform(context))
        return [
            Node(
                package='rosbridge_server',
                executable='rosbridge_websocket',
                name='rosbridge_websocket',
                output='screen',
                parameters=[{'port': rosbridge_port, 'use_sim_time': True}],
            ),
            Node(
                package='agrobot_webots',
                executable='operator_bridge',
                output='screen',
                parameters=[{
                    'frame': global_frame(context),
                    # Com VSLAM, o mapa inteiro do RTAB-Map; sem, o costmap
                    # global (24 x 24 m em volta do robô).
                    'map_topic': ('/rtabmap/map' if vslam_on
                                  else '/global_costmap/costmap'),
                    'map_occupied': 65 if vslam_on else 100,
                    'use_sim_time': True,
                }],
            ),
            Node(
                package='agrobot_webots',
                executable='operator_web',
                output='screen',
                parameters=[{
                    'port': int(
                        LaunchConfiguration('operator_port').perform(context)),
                    'rosbridge_port': rosbridge_port,
                    'data_dir': data_dir(),
                }],
            ),
        ]

    operator = OpaqueFunction(function=start_operator)

    def start_rviz(context):
        # Com slam ou vslam, o RViz usa o frame map; com slam, mostra o /map
        # e as elipses, e com vslam, a grade e o caminho do RTAB-Map.
        if flag(context, 'vslam'):
            config = 'nav_vslam.rviz'
        elif flag(context, 'slam'):
            config = 'nav_slam.rviz'
        else:
            config = 'nav.rviz'
        return [Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(webots_share, 'rviz', config)],
            parameters=[{'use_sim_time': True}],
            output='screen',
            condition=IfCondition(LaunchConfiguration('rviz')),
        )]

    rviz = OpaqueFunction(function=start_rviz)

    shutdown_on_webots_exit = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=webots,
            on_exit=[EmitEvent(event=Shutdown())],
        )
    )

    return LaunchDescription([
        # Os padrões são a configuração oficial do trabalho: a plantação, o
        # EKF e o VSLAM (RTAB-Map). A arena e o SLAM por LiDAR (slam:=true,
        # que com o VSLAM ligado roda só para comparação) são legado; o
        # SLAM por LiDAR sozinho é slam:=true vslam:=false.
        DeclareLaunchArgument('world', default_value='plantation_field.wbt'),
        DeclareLaunchArgument('nav', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('ekf', default_value='true'),
        DeclareLaunchArgument('slam', default_value='false'),
        DeclareLaunchArgument('waypoints', default_value=''),
        # Confere os waypoints pelas medidas do robô antes da missão e nos
        # cliques do RViz (waypoint_check.py). false desliga.
        DeclareLaunchArgument('waypoint_check', default_value='true'),
        # O WebotsLauncher troca 'world' pelo caminho de uma cópia temporária;
        # o nome original fica guardado para o waypoint_mission.
        SetLaunchConfiguration('world_name', LaunchConfiguration('world')),
        DeclareLaunchArgument('camera', default_value='true'),
        # Câmera RGB de aquisição de dados (/data_camera/...), desligada por
        # padrão para não pesar nas rodadas que não coletam imagens.
        DeclareLaunchArgument('data_camera', default_value='false'),
        # Gravação das fotos (data_recorder), ligada sempre que a câmera de
        # aquisição estiver: pasta (padrão dados/fotos/ no projeto) e
        # distância mínima entre fotos (m).
        DeclareLaunchArgument('data_record', default_value='true'),
        DeclareLaunchArgument('data_dir', default_value=''),
        DeclareLaunchArgument('data_min_distance', default_value='0.3'),
        # vslam exige ekf, camera e lidar3d: desligar um deles pede também
        # vslam:=false (o launch para com erro se faltar).
        DeclareLaunchArgument('vslam', default_value='true'),
        DeclareLaunchArgument('vslam_localization', default_value='false'),
        DeclareLaunchArgument('vslam_db', default_value=''),
        DeclareLaunchArgument('rtabmap_viz', default_value='false'),
        # Grade do VSLAM conferida contra o mapa já feito (stable_map.py):
        # as passadas repetidas não acumulam ruído. false: a grade do
        # próprio rtabmap em /rtabmap/map, como antes (para comparar).
        DeclareLaunchArgument('stable_map', default_value='true'),
        # Checagem de patinagem das rodas pela odometria visual (com
        # ekf:=true e camera:=true; sem efeito sem eles).
        DeclareLaunchArgument('slip_check', default_value='true'),
        # Rumo pelas fileiras (row_heading.py): o EKF recebe o yaw medido
        # pelo ângulo das fileiras no LiDAR 3D no lugar do yaw do IMU, que
        # deriva. Só com ekf:=true e lidar3d:=true. auto: só no olival;
        # true ou false forçam. false: yaw só pelo IMU.
        DeclareLaunchArgument('row_heading', default_value='auto'),
        # Ruído realista na IMU, nos encoders, no LiDAR e na câmera RGB-D
        # (sensor_noise.py). false: sensores ideais do Webots (rótulo
        # '-ideal' nos CSVs). noise_seed: 0 sorteia (a semente sai no log);
        # outro valor repete o ruído de uma rodada.
        DeclareLaunchArgument('sensor_noise', default_value='true'),
        DeclareLaunchArgument('noise_seed', default_value='0'),
        # Raio efetivo / nominal na odometria das rodas. auto: o da
        # calibração em config/wheel_calibration.yaml para o mundo e a
        # semente (1,0 se não houver); um número força.
        DeclareLaunchArgument('wheel_radius_scale', default_value='auto'),
        # Correção lateral do EKF (o escorregamento encosta abaixo): imu
        # (slope_slip.py, pela inclinação), rows (row_heading.py, pela
        # posição das fileiras) ou none. auto: o melhor no olival, none nos
        # outros mundos.
        DeclareLaunchArgument('lateral_correction', default_value='auto'),
        # Rodada de calibração (wheel_calibration.py): mede o raio efetivo,
        # o offset do roll e o ganho do escorregamento contra a pose
        # verdadeira.
        DeclareLaunchArgument('wheel_calibration', default_value='false'),
        # Teleoperação: joy (joystick) ou keyboard (teclado, num terminal
        # próprio). Vazio: sem teleoperação, o Nav2 manda direto no /cmd_vel.
        DeclareLaunchArgument('teleop', default_value=''),
        # Interface web do operador: página em http://localhost:<operator_port>
        # e rosbridge (WebSocket) em <rosbridge_port>.
        DeclareLaunchArgument('operator', default_value='false'),
        # Camada de segurança: collision_monitor com o LiDAR de segurança
        # entre todos os comandos (Nav2 e operador) e as rodas. false só
        # para comparar; o robô anda sem parada de segurança.
        DeclareLaunchArgument('safety', default_value='true'),
        # LiDAR 3D do topo (/lidar3d/points), usado pelo RTAB-Map. false
        # alivia a CPU nas rodadas sem VSLAM.
        DeclareLaunchArgument('lidar3d', default_value='true'),
        # Receptor GNSS RTK (/gps/fix) e EKF global com ele (/odometry/gps):
        # sensor principal, ligado por padrão (desliga sozinho na arena e
        # com ekf:=false). Três modos de localização no map:
        #   vslam:=true (padrão): RTAB-Map dono, GNSS gravado para comparar;
        #   vslam:=true gps_fusion:=true: GNSS + VSLAM fundidos;
        #   vslam:=false: só GNSS.
        # gps_degradation:=false tira as copas do caminho dos satélites (céu
        # aberto, sempre RTK fixo).
        DeclareLaunchArgument('gps', default_value='true'),
        DeclareLaunchArgument('gps_fusion', default_value='false'),
        DeclareLaunchArgument('gps_degradation', default_value='true'),
        DeclareLaunchArgument('operator_port', default_value='8080'),
        DeclareLaunchArgument('rosbridge_port', default_value='9090'),
        # Antes do Webots: se faltar o ekf, a câmera ou o mapa salvo, o launch
        # para com o erro sem abrir o Webots.
        vslam,
        teleop,
        safety,
        webots,
        agrobot_driver,
        robot_state_publisher,
        ekf_node,
        gps,
        slip_check,
        slam,
        navigation,
        mission,
        calibration_node,
        recorder,
        operator,
        rviz,
        shutdown_on_webots_exit,
    ])
