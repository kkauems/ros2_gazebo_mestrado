"""
Conversão entre latitude/longitude (WGS84) e UTM.

O Webots converte a posição do GPS (WorldInfo.gpsCoordinateSystem "WGS84")
projetando o mundo em UTM a partir do WorldInfo.gpsReference: um metro no
mundo é um metro em UTM. Por isso o agrobot_driver (ao somar o erro do RTK) e
o gnss_localizer (ao voltar para metros) usam a mesma projeção, como o
navsat_transform_node do robot_localization.

Série de Krüger até n³ (Karney 2011; a mesma da Wikipédia), com erro abaixo de
1 mm a menos de 3000 km do meridiano central. Sem ROS, só com math, para ser
testado sem o Webots.
"""

import math

# Elipsoide WGS84.
WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
UTM_K0 = 0.9996
UTM_E0 = 500000.0
UTM_N0_SOUTH = 10000000.0

_N = WGS84_F / (2.0 - WGS84_F)
_A = WGS84_A / (1.0 + _N) * (1.0 + _N ** 2 / 4.0 + _N ** 4 / 64.0)
_ALPHA = (_N / 2.0 - 2.0 * _N ** 2 / 3.0 + 5.0 * _N ** 3 / 16.0,
          13.0 * _N ** 2 / 48.0 - 3.0 * _N ** 3 / 5.0,
          61.0 * _N ** 3 / 240.0)
_BETA = (_N / 2.0 - 2.0 * _N ** 2 / 3.0 + 37.0 * _N ** 3 / 96.0,
         _N ** 2 / 48.0 + _N ** 3 / 15.0,
         17.0 * _N ** 3 / 480.0)
_DELTA = (2.0 * _N - 2.0 * _N ** 2 / 3.0 - 2.0 * _N ** 3,
          7.0 * _N ** 2 / 3.0 - 8.0 * _N ** 3 / 5.0,
          56.0 * _N ** 3 / 15.0)
_C = 2.0 * math.sqrt(_N) / (1.0 + _N)


def utm_zone(longitude):
    """Fuso UTM (1 a 60) de uma longitude em graus."""
    return int(math.floor((longitude + 180.0) / 6.0)) % 60 + 1


def central_meridian(zone):
    """Meridiano central do fuso, em graus."""
    return (zone - 1) * 6.0 - 180.0 + 3.0


def to_utm(latitude, longitude, zone=None):
    """
    (este, norte, fuso) em metros de uma latitude/longitude em graus.

    zone fixa o fuso (para pontos perto da borda ficarem no mesmo fuso da
    referência); None usa o da longitude. O norte do hemisfério sul tem o
    falso norte de 10 000 km, como no UTM.
    """
    if zone is None:
        zone = utm_zone(longitude)
    phi = math.radians(latitude)
    dlam = math.radians(longitude - central_meridian(zone))
    t = math.sinh(math.atanh(math.sin(phi))
                  - _C * math.atanh(_C * math.sin(phi)))
    xi = math.atan2(t, math.cos(dlam))
    eta = math.atanh(math.sin(dlam) / math.sqrt(1.0 + t * t))
    east = eta
    north = xi
    for j, alpha in enumerate(_ALPHA, start=1):
        east += alpha * math.cos(2 * j * xi) * math.sinh(2 * j * eta)
        north += alpha * math.sin(2 * j * xi) * math.cosh(2 * j * eta)
    east = UTM_E0 + UTM_K0 * _A * east
    north = UTM_K0 * _A * north
    if latitude < 0.0:
        north += UTM_N0_SOUTH
    return east, north, zone


def from_utm(east, north, zone, south=False):
    """(latitude, longitude) em graus de um ponto UTM do fuso zone."""
    if south:
        north -= UTM_N0_SOUTH
    xi = north / (UTM_K0 * _A)
    eta = (east - UTM_E0) / (UTM_K0 * _A)
    xi_p = xi
    eta_p = eta
    for j, beta in enumerate(_BETA, start=1):
        xi_p -= beta * math.sin(2 * j * xi) * math.cosh(2 * j * eta)
        eta_p -= beta * math.cos(2 * j * xi) * math.sinh(2 * j * eta)
    chi = math.asin(math.sin(xi_p) / math.cosh(eta_p))
    phi = chi
    for j, delta in enumerate(_DELTA, start=1):
        phi += delta * math.sin(2 * j * chi)
    lam = math.atan2(math.sinh(eta_p), math.cos(xi_p))
    return math.degrees(phi), central_meridian(zone) + math.degrees(lam)


def offset(latitude, longitude, d_east, d_north):
    """
    Latitude/longitude deslocadas d_east e d_north metros em UTM.

    É assim que o erro do receptor (em metros) entra na leitura do GPS do
    Webots: ida e volta pela mesma projeção que o gnss_localizer usa.
    """
    east, north, zone = to_utm(latitude, longitude)
    return from_utm(east + d_east, north + d_north, zone,
                    south=latitude < 0.0)


def fit_rigid_2d(source, target, anchor=None):
    """
    Rotação e translação 2D (sem escala) que levam source a target no
    sentido dos mínimos quadrados (Kabsch/Umeyama): target ~ R source + t.

    source, target: listas de (x, y) pareados. anchor: um par
    ((x, y) em source, (x, y) em target) que tem que casar exatamente; a
    rotação sai dos vetores a partir dele. É o caso do alinhamento do GNSS:
    o map nasce na pose de partida, então o ponto da partida fixa a
    translação, e um erro de escala da odometria (raio das rodas) não a
    desloca. Sem anchor, usa os centroides. Devolve (theta, tx, ty, rms) com
    rms o resíduo em metros.
    """
    n = len(source)
    if n < 2 or n != len(target):
        raise ValueError('fit_rigid_2d precisa de 2 ou mais pares.')
    if anchor is None:
        sx = sum(p[0] for p in source) / n
        sy = sum(p[1] for p in source) / n
        tx = sum(p[0] for p in target) / n
        ty = sum(p[1] for p in target) / n
    else:
        (sx, sy), (tx, ty) = anchor
    # Covariância cruzada: o ângulo que a maximiza.
    sxx = sxy = 0.0
    for (ax, ay), (bx, by) in zip(source, target):
        ax -= sx
        ay -= sy
        bx -= tx
        by -= ty
        sxx += ax * bx + ay * by
        sxy += ax * by - ay * bx
    theta = math.atan2(sxy, sxx)
    c, s = math.cos(theta), math.sin(theta)
    ox = tx - (c * sx - s * sy)
    oy = ty - (s * sx + c * sy)
    error = 0.0
    for (ax, ay), (bx, by) in zip(source, target):
        error += ((c * ax - s * ay + ox - bx) ** 2
                  + (s * ax + c * ay + oy - by) ** 2)
    return theta, ox, oy, math.sqrt(error / n)


def lever_arm_offset(roll, pitch, yaw, lever):
    """
    Deslocamento horizontal (dx, dy) da antena em relação ao base_link,
    no frame do mundo: R_z(yaw) R_y(pitch) R_x(roll) * lever.

    A antena fica 0,88 m acima do base_link: numa encosta de 5% (2,9 graus)
    ela sai 4,4 cm de cima dele, mais que o erro do RTK fixo.
    """
    lx, ly, lz = lever
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    # R_x(roll) * lever
    y1 = cr * ly - sr * lz
    z1 = sr * ly + cr * lz
    # R_y(pitch)
    x2 = cp * lx + sp * z1
    y2 = y1
    cy, sy = math.cos(yaw), math.sin(yaw)
    return cy * x2 - sy * y2, sy * x2 + cy * y2
