"""GNSS RTK simulado (gnss_model.py) e geometria (geodesy.py), sem ROS."""

import math

import numpy as np

from agrobot_webots import geodesy
from agrobot_webots import gnss_model as gm


def test_utm_round_trip():
    for lat, lon in ((41.266270, -6.625683), (41.8, -6.77),
                     (-22.9, -47.06)):
        east, north, zone = geodesy.to_utm(lat, lon)
        back = geodesy.from_utm(east, north, zone, south=lat < 0)
        assert abs(back[0] - lat) < 1e-8 and abs(back[1] - lon) < 1e-8


def test_utm_known_values():
    # Ponto de referência do olival: fuso 29 (meridiano central -9 graus),
    # a leste dele. Valores do PROJ (pyproj, +proj=utm +zone=29).
    east, north, zone = geodesy.to_utm(41.266270, -6.625683)
    assert zone == 29
    assert abs(east - 698885.4353) < 0.001
    assert abs(north - 4571035.0366) < 0.001


def test_offset_moves_meters_in_utm():
    lat, lon = 41.266270, -6.625683
    lat2, lon2 = geodesy.offset(lat, lon, 1.5, -0.7)
    e1, n1, zone = geodesy.to_utm(lat, lon)
    e2, n2, _ = geodesy.to_utm(lat2, lon2, zone)
    # Ida e volta pela série de Krüger: abaixo de 1 mm.
    assert abs(e2 - e1 - 1.5) < 1e-3 and abs(n2 - n1 + 0.7) < 1e-3


def test_fit_rigid_2d_recovers_rotation_and_translation():
    rng = np.random.default_rng(1)
    theta, tx, ty = math.radians(-31.0), 4.0, -2.5
    source = [(float(x), float(0.3 * x + rng.normal(0, 0.5)))
              for x in np.linspace(0, 10, 40)]
    c, s = math.cos(theta), math.sin(theta)
    target = [(c * x - s * y + tx + rng.normal(0, 0.01),
               s * x + c * y + ty + rng.normal(0, 0.01)) for x, y in source]
    got = geodesy.fit_rigid_2d(source, target)
    assert abs(got[0] - theta) < math.radians(0.2)
    assert abs(got[1] - tx) < 0.05 and abs(got[2] - ty) < 0.05
    assert got[3] < 0.03


def test_lever_arm_on_slope():
    lever = (0.0, 0.0, 0.88)
    # Plano: a antena fica em cima do base_link.
    assert np.allclose(geodesy.lever_arm_offset(0.0, 0.0, 1.0, lever),
                       (0.0, 0.0), atol=1e-12)
    # Robô olhando para +x numa encosta que sobe para +y (de través), com o
    # lado esquerdo (+y) mais alto: roll positivo (REP-103), e a antena
    # pende para o lado de baixo (-y).
    roll = math.atan(0.05)
    dx, dy = geodesy.lever_arm_offset(roll, 0.0, 0.0, lever)
    assert abs(dx) < 1e-12 and abs(dy + 0.88 * math.sin(roll)) < 1e-9
    # O mesmo robô girado 90 graus (olhando para +y): o lado de baixo é +x.
    dx, dy = geodesy.lever_arm_offset(roll, 0.0, math.pi / 2, lever)
    assert abs(dx - 0.88 * math.sin(roll)) < 1e-9 and abs(dy) < 1e-9
    # Subindo de frente (nariz para cima, pitch negativo): a antena vai para
    # trás.
    dx, dy = geodesy.lever_arm_offset(0.0, -math.atan(0.05), 0.0, lever)
    assert dx < -0.04 and abs(dy) < 1e-12


def canopy(x, y):
    # Oliveira típica do mundo: 3,4 m, tronco de 1,1 m, copa de 1,4 m.
    return gm.canopy_from_tree(x, y, 0.0, 3.4, 1.1, 1.4)


def test_foliage_path_through_canopy():
    c = [canopy(0.0, 0.0)]
    up = np.array([[0.0, 0.0, 1.0]])
    # Embaixo da copa, olhando para cima: atravessa a altura toda (2,3 m).
    assert abs(gm.foliage_paths((0.0, 0.0, 1.0), up, c)[0] - 2.3) < 1e-9
    # Ao lado (3 m), olhando para cima: nada.
    assert gm.foliage_paths((3.0, 0.0, 1.0), up, c)[0] == 0.0
    # A copa atrás da antena não conta.
    side = np.array([[1.0, 0.0, 0.0]])
    assert gm.foliage_paths((3.0, 0.0, 2.25), side, c)[0] == 0.0
    assert abs(gm.foliage_paths((-3.0, 0.0, 2.25), side, c)[0] - 2.8) < 1e-9


def run(receiver, antenna, seconds, dt=0.192):
    states = []
    errors = []
    for _ in range(int(seconds / dt)):
        state, error, _ = receiver.step(dt, np.asarray(antenna, dtype=float))
        states.append(state)
        if error is not None:
            errors.append(math.hypot(error[0], error[1]))
    return states, np.array(errors)


def test_open_sky_keeps_fix_with_centimeter_error():
    receiver = gm.RtkReceiver(3, [canopy(30.0, 30.0)])
    states, errors = run(receiver, (0.0, 0.0, 1.1), 120.0)
    assert set(states) == {gm.FIX}
    assert np.sqrt(np.mean(errors ** 2)) < 0.03


def test_under_canopy_degrades_and_recovers():
    trees = [canopy(x, y) for x in (-7.0, 0.0, 7.0) for y in (-7.0, 0.0, 7.0)]
    receiver = gm.RtkReceiver(5, trees)
    run(receiver, (3.5, 3.5, 1.1), 20.0)
    assert receiver.state == gm.FIX
    # Embaixo da copa (a 0,5 m do tronco): perde o fixo.
    states, errors = run(receiver, (0.5, 0.0, 1.1), 30.0)
    assert gm.FIX not in states[-10:]
    if len(errors):
        assert np.sqrt(np.mean(errors ** 2)) > 0.1
    # De volta ao meio da entrelinha: refixa em menos de 30 s.
    states, _ = run(receiver, (3.5, 3.5, 1.1), 30.0)
    assert states[-1] == gm.FIX


def test_degradation_off_ignores_canopy():
    receiver = gm.RtkReceiver(5, [canopy(0.0, 0.0)], degradation=False)
    states, _ = run(receiver, (0.0, 0.0, 1.1), 10.0)
    assert set(states) == {gm.FIX}


def test_ideal_receiver_has_no_error():
    receiver = gm.RtkReceiver(0, ideal=True)
    states, errors = run(receiver, (0.0, 0.0, 1.0), 5.0)
    assert set(states) == {gm.FIX} and np.all(errors == 0.0)


def test_same_seed_repeats():
    a = run(gm.RtkReceiver(9, [canopy(1.0, 0.0)]), (0.0, 0.0, 1.1), 20.0)
    b = run(gm.RtkReceiver(9, [canopy(1.0, 0.0)]), (0.0, 0.0, 1.1), 20.0)
    assert a[0] == b[0] and np.array_equal(a[1], b[1])


def test_fit_rigid_2d_anchor_ignores_odometry_scale():
    # Odometria 2% longa (raio das rodas): com a âncora na partida, a origem
    # fica exata e o ângulo também (a escala não gira nada).
    theta = math.radians(12.0)
    c, s = math.cos(theta), math.sin(theta)
    gnss = [(float(x), 0.0) for x in np.linspace(0, 10, 50)]
    odom = [(1.02 * (c * x - s * y), 1.02 * (s * x + c * y)) for x, y in gnss]
    got = geodesy.fit_rigid_2d(gnss, odom, anchor=(gnss[0], odom[0]))
    assert abs(got[0] - theta) < 1e-9
    assert abs(got[1]) < 1e-9 and abs(got[2]) < 1e-9
    free = geodesy.fit_rigid_2d(gnss, odom)
    assert math.hypot(free[1], free[2]) > 0.05
