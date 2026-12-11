#!/usr/bin/env python3
"""
Gera os arquivos de dados do site (site/js/malha_chassi.js e
site/js/trajetorias.js).

O site abre direto do disco (file://), e o navegador não deixa uma página
assim ler outros arquivos com fetch. Por isso a malha do chassi e as
trajetórias vão embutidas em arquivos .js comuns.

Uso (na raiz do repositório):
    python3 site/gerar_dados.py [pasta_dos_resultados ...]

pastas_dos_resultados: onde estão os *_trajetoria.csv das rodadas de RUNS e RUNS_OLIVAL
(resultados/passo3_comparacao/ e resultados/gnss_rtk/comparacao_modos/ dos
arquivos do projeto); cada rodada é procurada em todas. Sem pastas, só a
malha é gerada.
"""

import base64
import csv
import json
import os
import sys

SITE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(SITE)
MESH = os.path.join(REPO, 'agrobot_webots', 'meshes', 'chassis.stl')

# Rodadas mostradas no site: (prefixo do CSV, ATE em m).
# Plantação, caso 2. Passo 3 (outubro, sensores ideais): a de ATE mediano de
# cada método. GNSS RTK (dezembro, ruído realista, semente 101): os três
# modos de localização no map, um por rodada.
RUNS = {
    'ekf': ('caso2_plantacao_ida_volta_ekf_20261029-143152', 0.23),
    'ekf+vslam': ('caso2_plantacao_ida_volta_ekf+vslam_20261029-120833', 0.13),
    'ekf+slam': ('caso2_plantacao_ida_volta_ekf+slam_20261029-130903', 3.87),
    'vslam-gnss': ('caso2_plantacao_ida_volta_ekf-vo+vslam+gps_20261209-223638', 0.14),
    'gnss': ('caso2_plantacao_ida_volta_ekf-vo+gps_20261210-143412', 0.06),
    'gnss+vslam': ('caso2_plantacao_ida_volta_ekf-vo+vslam+gps-fusao_20261210-145301',
                   0.06),
}
# Olival, caso 4 (~160 m), GNSS RTK, semente 202 (a única com os três modos).
RUNS_OLIVAL = {
    'vslam-gnss': ('caso4_olival_ida_volta_ekf-vo-rumo-cal-incl+vslam+gps_'
                   '20261210-220952', 0.63),
    'gnss': ('caso4_olival_ida_volta_ekf-vo-rumo-cal-incl+gps_20261210-232422',
             0.23),
    'gnss+vslam': ('caso4_olival_ida_volta_ekf-vo-rumo-cal-incl+vslam+gps-fusao_'
                   '20261211-010626', 0.18),
}


def write_mesh():
    with open(MESH, 'rb') as f:
        data = base64.b64encode(f.read()).decode()
    with open(os.path.join(SITE, 'js', 'malha_chassi.js'), 'w') as f:
        f.write('// Gerado por site/gerar_dados.py a partir de '
                'agrobot_webots/meshes/chassis.stl. Não edite.\n')
        f.write(f'window.MALHA_CHASSI = "{data}";\n')


def find(folders, name):
    for folder in folders:
        path = os.path.join(folder, name)
        if os.path.exists(path):
            return path
    sys.exit(f'gerar_dados.py: {name} não está em {", ".join(folders)}')


def read_runs(folders, runs, step):
    """Uma amostra a cada step linhas do CSV de cada rodada."""
    out = {}
    for mode, (prefix, ate) in runs.items():
        path = find(folders, prefix + '_trajetoria.csv')
        rows = []
        with open(path) as f:
            for i, row in enumerate(csv.DictReader(f)):
                if i % step:
                    continue
                values = [round(float(row[k]), 3) for k in (
                    't_s', 'est_x', 'est_y', 'est_yaw',
                    'real_x', 'real_y', 'real_yaw')]
                rows.append(values + [int(row['waypoint_atual'])])
        out[mode] = {'rodada': prefix, 'ate': ate, 'amostras': rows}
    return out


def write_trajectories(folders):
    with open(os.path.join(SITE, 'js', 'trajetorias.js'), 'w') as f:
        f.write('// Gerado por site/gerar_dados.py a partir dos CSVs do passo 3 '
                'e da comparação do GNSS (resultados/). Não edite.\n')
        f.write('// Colunas: t, est_x, est_y, est_yaw, real_x, real_y, '
                'real_yaw, waypoint_atual\n')
        f.write('window.TRAJETORIAS = ')
        json.dump(read_runs(folders, RUNS, 2), f, separators=(',', ':'))
        f.write(';\n')
        # O caso 4 dura ~7 min: uma amostra a cada 4 linhas (~0,8 s).
        f.write('window.TRAJETORIAS_OLIVAL = ')
        json.dump(read_runs(folders, RUNS_OLIVAL, 4), f, separators=(',', ':'))
        f.write(';\n')


if __name__ == '__main__':
    write_mesh()
    if len(sys.argv) > 1:
        write_trajectories(sys.argv[1:])
