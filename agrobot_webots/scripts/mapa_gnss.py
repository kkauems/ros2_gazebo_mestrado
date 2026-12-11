#!/usr/bin/env python3
"""
Mapa da disponibilidade do RTK no olival (gnss_model.py), fora da simulação.

Para cada ponto de uma grade sobre o mundo, conta quantos dos satélites
virtuais a antena do robô (1,12 m do chão) vê com as copas das oliveiras
no caminho, e classifica o ponto pelo que o receptor faria parado ali:
fixo (>= FIX_REGAIN_SATS, refixa), mantém o fixo (>= FIX_KEEP_SATS, se já
vinha fixo), flutuante (>= FLOAT_MIN_SATS) ou pior. É a figura e os números
de "onde o RTK funciona" para a dissertação; as missões gravam o estado real
ao longo da rota (gps_estado nos CSVs).

    python3 agrobot_webots/scripts/mapa_gnss.py                # olival, semente 1
    python3 agrobot_webots/scripts/mapa_gnss.py --sementes 1 2 3 -o mapa.png

O chão vem da base das oliveiras (interpolada), e a constelação sai da
semente, como no driver (lá a semente é a do ruído + 7919).
"""

import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))

from agrobot_webots import gnss_model as gm  # noqa: E402
import exportar_plantas  # noqa: E402

# Antena acima do chão: base_link a 0,24 m + gnss_link a 0,88 m.
ANTENNA_HEIGHT = 1.12


def ground(trees, x, y):
    """Altura do chão em (x, y) pela base das árvores (IDW)."""
    d = np.hypot(trees[:, 0] - x, trees[:, 1] - y) + 0.1
    w = 1.0 / d ** 2
    return float((w * trees[:, 2]).sum() / w.sum())


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('--mundo', default='olive_grove')
    parser.add_argument('--sementes', nargs='+', type=int, default=[1])
    parser.add_argument('--passo', type=float, default=0.5,
                        help='espaçamento da grade (m)')
    parser.add_argument('-o', '--saida', default='',
                        help='PNG do mapa (pede python3-matplotlib)')
    args = parser.parse_args()

    plants = [p for p in exportar_plantas.read_plants(args.mundo)
              if p['tipo'] == 'oliveira']
    if not plants:
        sys.exit(f'Nenhuma OliveTree em {args.mundo}.')
    # O exportar_plantas guarda o meio da copa (z_largo, que começa 0,25 m
    # acima do tronco): o tronco sai de volta dele.
    canopies = [gm.canopy_from_tree(
        p['x'], p['y'], p['z'], p['altura'],
        2.0 * p['z_largo'] - 0.25 - p['altura'], p['raio_largo'])
        for p in plants]
    trees = np.array([[p['x'], p['y'], p['z']] for p in plants])
    xs = np.arange(trees[:, 0].min() - 4, trees[:, 0].max() + 4, args.passo)
    ys = np.arange(trees[:, 1].min() - 4, trees[:, 1].max() + 4, args.passo)
    counts = []
    for seed in args.sementes:
        receiver = gm.RtkReceiver(seed, canopies)
        grid = np.zeros((len(ys), len(xs)), dtype=int)
        for i, y in enumerate(ys):
            for j, x in enumerate(xs):
                antenna = np.array([x, y, ground(trees, x, y)
                                    + ANTENNA_HEIGHT])
                grid[i, j] = receiver.visible_mask(antenna).sum()
        counts.append(grid)
    counts = np.array(counts)
    total = gm.SATELLITE_COUNT

    # Distância de cada ponto ao tronco mais perto, para separar o que fica
    # sob a copa do resto.
    gx, gy = np.meshgrid(xs, ys)
    nearest = np.min(np.hypot(gx[None] - trees[:, 0, None, None],
                              gy[None] - trees[:, 1, None, None]), axis=0)
    radius = np.mean([p['raio_largo'] for p in plants])
    print(f'{args.mundo}: {len(plants)} oliveiras, {total} satélites, '
          f'sementes {args.sementes}, grade de {args.passo} m')
    print('| Onde | Pontos | Satélites visíveis (mediana) | refixa '
          f'(>= {gm.FIX_REGAIN_SATS}) | mantém o fixo (>= {gm.FIX_KEEP_SATS})'
          f' | só flutuante ou pior (< {gm.FIX_KEEP_SATS}) |')
    print('|---|---|---|---|---|---|')
    for name, mask in (
            ('sob a copa (até o raio)', nearest <= radius),
            ('borda (raio a raio + 1 m)',
             (nearest > radius) & (nearest <= radius + 1.0)),
            ('entrelinha (mais longe)', nearest > radius + 1.0)):
        values = counts[:, mask].ravel()
        print(f'| {name} | {mask.sum()} | {np.median(values):.0f} | '
              f'{100 * np.mean(values >= gm.FIX_REGAIN_SATS):.0f}% | '
              f'{100 * np.mean(values >= gm.FIX_KEEP_SATS):.0f}% | '
              f'{100 * np.mean(values < gm.FIX_KEEP_SATS):.0f}% |')

    if args.saida:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(12, 7))
        image = ax.imshow(counts.min(axis=0), origin='lower', cmap='viridis',
                          extent=(xs[0], xs[-1], ys[0], ys[-1]),
                          vmin=0, vmax=total)
        ax.contour(xs, ys, counts.min(axis=0), levels=[gm.FIX_KEEP_SATS],
                   colors='red', linewidths=0.8)
        ax.plot(trees[:, 0], trees[:, 1], 'k.', markersize=3)
        ax.set_xlabel('x (m, leste)')
        ax.set_ylabel('y (m, norte)')
        ax.set_title('Satélites visíveis da antena (pior semente); vermelho: '
                     f'limite para manter o RTK fixo ({gm.FIX_KEEP_SATS})')
        fig.colorbar(image, ax=ax, label='satélites visíveis')
        fig.tight_layout()
        fig.savefig(args.saida, dpi=150)
        print(f'Mapa em {args.saida}')


if __name__ == '__main__':
    main()
