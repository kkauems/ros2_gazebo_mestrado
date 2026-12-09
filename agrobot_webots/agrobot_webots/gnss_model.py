"""
Receptor GNSS RTK simulado: estado da solução (fixo, flutuante, autônomo ou
sem sinal) e erro da posição, com o céu obstruído pelas copas das árvores.

O GPS do Webots é perfeito (accuracy 0) e não sabe o que há entre a antena e
o céu. Aqui entram as duas coisas que fazem um RTK real degradar num pomar:

1. Constelação virtual: SATELLITE_COUNT satélites fixos no céu (azimute e
   elevação sorteados pela semente, acima da máscara de elevação), como um
   receptor multiconstelação (GPS, Galileo, GLONASS, BeiDou) vê de 25 a 35.
   Cada satélite está visível se a linha da antena até ele não atravessa mais
   que FOLIAGE_BLOCK_PATH metros de copa. As copas das oliveiras são
   elipsoides (raio da copa na horizontal, do alto do tronco ao topo na
   vertical), lidos do mundo pelo driver.

2. Máquina de estados do RTK, com o que os receptores fazem:
   - Fixo (ambiguidades inteiras resolvidas): erro de ~1 cm. Mantém-se
     enquanto há pelo menos FIX_KEEP_SATS satélites "travados" (visíveis há
     LOCK_TIME s: depois de passar atrás de uma copa, a fase da portadora
     precisa ser readquirida).
   - Flutuante (ambiguidades reais): erro de decímetros que vaga devagar.
     Volta a fixo depois de FIX_REGAIN_SATS satélites travados por um tempo
     sorteado a cada perda (tempo de refixação).
   - Autônomo (sem correção útil): erro de metro, com menos de
     FLOAT_MIN_SATS visíveis.
   - Sem sinal: menos de 4 satélites visíveis; nenhuma posição.

O erro de cada estado é um processo de Gauss-Markov (vaga devagar, como o
erro real, que é correlacionado no tempo) mais um ruído branco. Os três
processos correm o tempo todo, então trocar de estado não dá saltos
artificiais além da diferença de exatidão.

Referências dos números (receptor de baixo custo de dupla frequência, como o
u-blox ZED-F9P): RTK 0,01 m + 1 ppm CEP, convergência < 10 s, autônomo
1,5 m CEP. Flutuante: 0,2 a 1 m, conforme a geometria e o tempo convergindo.

Simplificações (citar na dissertação): satélites parados no céu durante a
rodada (andam ~0,5 grau por minuto), copa como elipsoide sólido (folhagem é
parcialmente transparente: a borda fina não bloqueia, pelo FOLIAGE_BLOCK_PATH),
sem multicaminho de troncos e chão, sem fixos errados (fixo com a ambiguidade
errada, raro mas possível sob copa), sem latência e sem perda da correção da
base (rádio/NTRIP). As plantas da plantação (milho de 0,9 a 1,6 m) não entram:
a antena fica acima delas na maior parte do céu e o milho atenua pouco.

Sem ROS: só numpy, para os testes rodarem sem o Webots.
"""

import math

import numpy as np

# Constelação virtual.
SATELLITE_COUNT = 28
ELEVATION_MASK = math.radians(10.0)
# Satélite bloqueado se a linha até ele passa por pelo menos isto de copa
# (m). A borda da copa é rala: um raio que só raspa nela ainda chega.
FOLIAGE_BLOCK_PATH = 0.3

# Máquina de estados. O mínimo teórico do RTK são 5 satélites, mas um
# receptor de baixo custo só fixa (e segura o fixo) com muitos sinais bons de
# dupla frequência: perto da folhagem os que sobram chegam atenuados e com
# multicaminho, e a ambiguidade não fecha. Os limiares abaixo, em satélites
# livres de copa de uma constelação de 28, são esse indicador (escolhas, não
# medidas num receptor): no meio da entrelinha do olival a antena vê ~25, na
# borda da copa ~22 e embaixo dela ~13 (scripts/mapa_gnss.py).
LOCK_TIME = 2.0             # s visível para a fase voltar a contar no RTK
FIX_KEEP_SATS = 14          # travados para manter o fixo (metade do céu)
FIX_REGAIN_SATS = 18        # travados para refixar (ver REFIX_TIME_*)
FLOAT_MIN_SATS = 6          # visíveis para o flutuante
SINGLE_MIN_SATS = 4         # visíveis para uma posição autônoma
# Tempo para refixar depois de uma perda: mínimo mais exponencial (s). O
# ZED-F9P converge em < 10 s com o céu aberto; sob copa leva mais.
REFIX_TIME_MIN = 3.0
REFIX_TIME_MEAN_EXTRA = 5.0

FIX = 'fixo'
FLOAT = 'flutuante'
SINGLE = 'autonomo'
NONE = 'sem_sinal'
STATES = (FIX, FLOAT, SINGLE, NONE)

# Erro horizontal por eixo (1 sigma), em metros: (Gauss-Markov, tau em s,
# ruído branco). O vertical é VERTICAL_FACTOR vezes isso.
ERROR_MODEL = {
    # 0,01 m CEP ~ 0,0085 m por eixo; 1 ppm a 1 km da base soma 1 mm.
    FIX: (0.007, 60.0, 0.005),
    FLOAT: (0.35, 30.0, 0.05),
    SINGLE: (1.0, 60.0, 0.3),
}
VERTICAL_FACTOR = 1.8
# Desvio-padrão horizontal por eixo que o receptor declara na covariância
# do NavSatFix (o que o EKF usa). Um pouco acima do erro simulado de cada
# estado, como os receptores costumam declarar.
REPORTED_STD = {FIX: 0.015, FLOAT: 0.5, SINGLE: 1.5}


def satellite_directions(rng, count=SATELLITE_COUNT, mask=ELEVATION_MASK):
    """
    Vetores unitários (count, 3), no frame ENU, de satélites espalhados por
    igual no céu acima da máscara (sin da elevação uniforme).
    """
    sin_el = rng.uniform(math.sin(mask), 1.0, count)
    elevation = np.arcsin(sin_el)
    azimuth = rng.uniform(0.0, 2.0 * math.pi, count)
    return np.stack([np.cos(elevation) * np.cos(azimuth),
                     np.cos(elevation) * np.sin(azimuth),
                     np.sin(elevation)], axis=-1)


def canopy_from_tree(x, y, z, height, trunk_height, crown_radius):
    """
    Elipsoide da copa de uma OliveTree (translation na base do tronco):
    (centro x, y, z, raio horizontal, raio vertical). A copa vai do alto do
    tronco ao topo da árvore (OliveTree.proto: pernadas e tufos a partir de
    trunkHeight + 0,25 m, achatados).
    """
    bottom = z + trunk_height
    top = z + height
    return (x, y, 0.5 * (bottom + top), crown_radius, 0.5 * (top - bottom))


def foliage_paths(antenna, directions, canopies):
    """
    Metros de copa (soma de todas as copas) que a linha da antenna até cada
    satélite atravessa. antenna (3,), directions (S, 3), canopies (T, 5).
    """
    if len(canopies) == 0:
        return np.zeros(len(directions))
    c = np.asarray(canopies, dtype=float)
    radii = np.stack([c[:, 3], c[:, 3], c[:, 4]], axis=-1)       # (T, 3)
    # No espaço em que a copa vira a esfera unitária.
    q = (np.asarray(antenna, dtype=float) - c[:, :3]) / radii    # (T, 3)
    v = directions[None, :, :] / radii[:, None, :]               # (T, S, 3)
    a = np.sum(v * v, axis=-1)
    b = 2.0 * np.sum(v * q[:, None, :], axis=-1)
    cc = np.sum(q * q, axis=-1)[:, None] - 1.0
    disc = b * b - 4.0 * a * cc
    hit = disc > 0.0
    root = np.sqrt(np.where(hit, disc, 0.0))
    t1 = (-b - root) / (2.0 * a)
    t2 = (-b + root) / (2.0 * a)
    # Só o trecho à frente da antena (t > 0); t em metros (direção unitária).
    length = np.where(hit, np.clip(t2, 0.0, None) - np.clip(t1, 0.0, None),
                      0.0)
    return length.sum(axis=0)


class RtkReceiver:
    """Estado da solução RTK e erro da posição, passo a passo."""

    def __init__(self, seed, canopies=(), ideal=False, degradation=True):
        """
        seed: repete a constelação e o erro. canopies: elipsoides das copas
        (canopy_from_tree). ideal: sem erro e sempre fixo (sensor_noise:=
        false). degradation: False ignora as copas (céu aberto), para
        comparar.
        """
        self.rng = np.random.default_rng(seed)
        self.directions = satellite_directions(self.rng)
        self.canopies = np.asarray(canopies, dtype=float).reshape(-1, 5)
        self.ideal = ideal
        self.degradation = degradation and not ideal
        self.state = FIX
        self.clear_time = np.full(len(self.directions), LOCK_TIME)
        self.regain_needed = 0.0
        self.regain_time = 0.0
        self.bias = {s: self.rng.normal(0.0, sigma, 3) * self._vertical()
                     for s, (sigma, _, _) in ERROR_MODEL.items()}
        self.visible = len(self.directions)
        self.locked = len(self.directions)

    @staticmethod
    def _vertical():
        return np.array([1.0, 1.0, VERTICAL_FACTOR])

    def visible_mask(self, antenna):
        """Satélites com a linha livre a partir da antena (ENU, m)."""
        if not self.degradation or len(self.canopies) == 0:
            return np.ones(len(self.directions), dtype=bool)
        # Só as copas a menos de 40 m: as outras ficam abaixo da máscara.
        near = (np.hypot(self.canopies[:, 0] - antenna[0],
                         self.canopies[:, 1] - antenna[1]) < 40.0)
        paths = foliage_paths(antenna, self.directions, self.canopies[near])
        return paths < FOLIAGE_BLOCK_PATH

    def step(self, dt, antenna):
        """
        Avança dt segundos com a antena na posição verdadeira antenna (ENU,
        m, no mundo). Devolve (estado, erro ENU (3,) em m, sigma horizontal
        declarado em m); erro e sigma None sem sinal.
        """
        if self.ideal:
            self.visible = self.locked = len(self.directions)
            return FIX, np.zeros(3), REPORTED_STD[FIX]
        visible = self.visible_mask(antenna)
        self.clear_time = np.where(visible, self.clear_time + dt, 0.0)
        self.visible = int(visible.sum())
        self.locked = int((self.clear_time >= LOCK_TIME).sum())
        self._update_state(dt)
        # Os erros dos três estados correm sempre.
        for state, (sigma, tau, _) in ERROR_MODEL.items():
            phi = math.exp(-dt / tau)
            self.bias[state] = (
                phi * self.bias[state]
                + math.sqrt(1.0 - phi * phi) * sigma
                * self.rng.normal(0.0, 1.0, 3) * self._vertical())
        if self.state == NONE:
            return NONE, None, None
        white = ERROR_MODEL[self.state][2]
        error = (self.bias[self.state]
                 + self.rng.normal(0.0, white, 3) * self._vertical())
        return self.state, error, REPORTED_STD[self.state]

    def _update_state(self, dt):
        if self.visible < SINGLE_MIN_SATS:
            self._lose_fix(NONE)
            return
        if self.visible < FLOAT_MIN_SATS:
            self._lose_fix(SINGLE)
            return
        if self.state == FIX:
            if self.locked < FIX_KEEP_SATS:
                self._lose_fix(FLOAT)
            return
        # Flutuante (ou voltando de autônomo/sem sinal): refixa depois de
        # regain_needed segundos seguidos com satélites travados suficientes.
        self.state = FLOAT
        if self.locked >= FIX_REGAIN_SATS:
            self.regain_time += dt
            if self.regain_time >= self.regain_needed:
                self.state = FIX
        else:
            self.regain_time = 0.0

    def _lose_fix(self, state):
        if self.state == FIX:
            self.regain_needed = (REFIX_TIME_MIN + self.rng.exponential(
                REFIX_TIME_MEAN_EXTRA))
        self.regain_time = 0.0
        self.state = state
