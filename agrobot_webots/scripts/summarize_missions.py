#!/usr/bin/env python3
"""
Resume as missões de waypoints gravadas pelo waypoint_mission.

Lê os pares <caso>_<modo>_<data>_waypoints.csv / _trajetoria.csv e imprime
uma tabela em Markdown, uma linha por rodada:

    python3 agrobot_webots/scripts/summarize_missions.py            # dados/missions/ do projeto
    python3 agrobot_webots/scripts/summarize_missions.py <pasta ou CSVs>

Colunas:
- atingidos: waypoints com status "atingido" / total;
- tempo: tempo de simulação até o fim da missão (s);
- distância: caminho percorrido de verdade (pose do Supervisor, m);
- erro final: distância verdadeira entre o robô e o último waypoint (m);
- ATE: raiz do erro quadrático médio da posição estimada contra a
  verdadeira ao longo da trajetória (m), sem alinhar as trajetórias (as duas
  começam no mesmo frame, o da partida);
- erro máx.: maior erro de localização na trajetória (m);
- yaw máx.: maior erro de orientação na trajetória (graus).

Rodadas com o GNSS RTK (gps:=true) ganham mais três colunas:
- ATE GNSS e máx. GNSS: o mesmo, para a estimativa do EKF global com o
  GNSS (gps_ekf_*), que na rodada com VSLAM roda em paralelo, só para
  comparar;
- % fixo: fração da trajetória com o RTK fixo (o resto é flutuante,
  autônomo, sem sinal ou antes do alinhamento).

Rodadas com a fusão VSLAM + GNSS (gps_fusion:=true) ganham ainda ATE VSLAM
e máx. VSLAM: o erro da pose só do VSLAM (frame map_vslam, vslam_*), para
ver quanto o GNSS corrigiu.
"""

import argparse
import csv
import glob
import math
import os


def read_rows(path):
    with open(path, newline='') as csv_file:
        return list(csv.DictReader(csv_file))


def number(value):
    return float(value) if value not in (None, '') else None


def rms(values):
    return math.sqrt(sum(e * e for e in values) / len(values)) \
        if values else None


def summarize(waypoints_path):
    waypoints = read_rows(waypoints_path)
    name = os.path.basename(waypoints_path)[:-len('_waypoints.csv')]
    # <caso>_<modo>_<AAAAMMDD-HHMMSS>
    case_and_mode, stamp = name.rsplit('_', 1)
    case, mode = case_and_mode.rsplit('_', 1)
    reached = sum(1 for row in waypoints if row['status'] == 'atingido')
    last = waypoints[-1]
    errors = []
    yaw_errors = []
    gps_errors = []
    gps_states = []
    vslam_errors = []
    trajectory_path = waypoints_path.replace('_waypoints.csv',
                                             '_trajetoria.csv')
    if os.path.exists(trajectory_path):
        for row in read_rows(trajectory_path):
            values = [number(row[k]) for k in
                      ('est_x', 'est_y', 'real_x', 'real_y')]
            if None not in values:
                ex, ey, rx, ry = values
                errors.append(math.hypot(ex - rx, ey - ry))
            yaws = [number(row[k]) for k in ('est_yaw', 'real_yaw')]
            if None not in yaws:
                diff = yaws[0] - yaws[1]
                yaw_errors.append(abs(math.degrees(
                    math.atan2(math.sin(diff), math.cos(diff)))))
            if 'gps_estado' in row:
                gps_states.append(row['gps_estado'])
                values = [number(row[k]) for k in
                          ('gps_ekf_x', 'gps_ekf_y', 'real_x', 'real_y')]
                if None not in values:
                    gx, gy, rx, ry = values
                    gps_errors.append(math.hypot(gx - rx, gy - ry))
            if 'vslam_x' in row:
                values = [number(row[k]) for k in
                          ('vslam_x', 'vslam_y', 'real_x', 'real_y')]
                if None not in values:
                    vx, vy, rx, ry = values
                    vslam_errors.append(math.hypot(vx - rx, vy - ry))
    ate = rms(errors)
    return {
        'caso': case,
        'modo': mode,
        'data': stamp,
        'atingidos': f'{reached}/{len(waypoints)}',
        'tempo': number(last['t_saida_s']),
        'distância': number(last['distancia_real_m']),
        'erro final': number(last['erro_real_alvo_m']),
        'ATE': ate,
        'erro máx.': max(errors) if errors else None,
        'yaw máx.': max(yaw_errors) if yaw_errors else None,
        'ATE GNSS': rms(gps_errors),
        'máx. GNSS': max(gps_errors) if gps_errors else None,
        '% fixo': (100.0 * gps_states.count('fixo') / len(gps_states)
                   if gps_states else None),
        'ATE VSLAM': rms(vslam_errors),
        'máx. VSLAM': max(vslam_errors) if vslam_errors else None,
    }


# dados/missions/ no projeto, onde o launch grava os CSVs das missões.
MISSIONS_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    'dados', 'missions')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument(
        'paths', nargs='*',
        default=[MISSIONS_DIR],
        help='pastas ou arquivos *_waypoints.csv (padrão: dados/missions/ '
             'do projeto)')
    args = parser.parse_args()
    files = []
    for path in args.paths:
        if os.path.isdir(path):
            files += glob.glob(os.path.join(path, '*_waypoints.csv'))
        else:
            files.append(path)
    rows = sorted((summarize(f) for f in files),
                  key=lambda r: (r['caso'], r['modo'], r['data']))
    columns = ['caso', 'modo', 'data', 'atingidos', 'tempo', 'distância',
               'erro final', 'ATE', 'erro máx.', 'yaw máx.']
    if any(row['% fixo'] is not None for row in rows):
        columns += ['ATE GNSS', 'máx. GNSS', '% fixo']
    if any(row['ATE VSLAM'] is not None for row in rows):
        columns += ['ATE VSLAM', 'máx. VSLAM']
    print('| ' + ' | '.join(columns) + ' |')
    print('|' + '---|' * len(columns))
    for row in rows:
        cells = []
        for column in columns:
            value = row[column]
            if isinstance(value, float):
                digits = 0 if column in ('tempo', '% fixo') else \
                    1 if column == 'yaw máx.' else 2
                value = f'{value:.{digits}f}'
            cells.append('' if value is None else str(value))
        print('| ' + ' | '.join(cells) + ' |')


if __name__ == '__main__':
    main()
