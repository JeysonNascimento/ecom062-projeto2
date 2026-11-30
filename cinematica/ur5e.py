"""Modelo cinemático do UR5e — convenção DH **padrão** (Denavit-Hartenberg clássica).

Cada elo i contribui com  A_i = Rot_z(θ_i) · Trans_z(d_i) · Trans_x(a_i) · Rot_x(α_i)
e a cinemática direta é   T_0^6(q) = A_1(q1) A_2(q2) … A_6(q6).

Referenciais:
  {0} = referencial "base" do UR (coincide com o mundo do MuJoCo nesta cena);
  {6} = flange (tool0) — no MuJoCo é o site `attachment_site`.

Dois conjuntos de parâmetros:
  DH_MENAGERIE — cotas usadas no MJCF do MuJoCo Menagerie (arredondadas ao mm);
  DH_OFICIAL   — cotas da folha de dados da Universal Robots (UR5e).
A diferença entre eles (≤ 0,7 mm por cota) é discutida na Parte A.
"""
import numpy as np

#              a [m]     α [rad]      d [m]
DH_OFICIAL = np.array([
    [0.0,      np.pi / 2,  0.1625],
    [-0.425,   0.0,        0.0],
    [-0.3922,  0.0,        0.0],
    [0.0,      np.pi / 2,  0.1333],
    [0.0,     -np.pi / 2,  0.0997],
    [0.0,      0.0,        0.0996],
])

DH_MENAGERIE = np.array([
    [0.0,      np.pi / 2,  0.163],
    [-0.425,   0.0,        0.0],
    [-0.392,   0.0,        0.0],
    [0.0,      np.pi / 2,  0.134],   # 0.138 - 0.131 + 0.127
    [0.0,     -np.pi / 2,  0.100],
    [0.0,      0.0,        0.100],
])

DH = DH_MENAGERIE          # parâmetros usados por padrão (os do simulador)
OFFSET = np.zeros(6)       # θ_i = q_i + OFFSET_i  (no Menagerie não há offset)

NOMES_JUNTAS = ["ombro_pan", "ombro_lift", "cotovelo", "punho_1", "punho_2", "punho_3"]

# Limites (folha de dados UR5e: ±360° em todas as juntas, 180°/s em todas).
# O MJCF do Menagerie restringe o cotovelo a ±180° (autocolisão) — adotamos o mais restritivo.
Q_MIN = np.array([-2 * np.pi, -2 * np.pi, -np.pi, -2 * np.pi, -2 * np.pi, -2 * np.pi])
Q_MAX = -Q_MIN
QD_MAX = np.full(6, np.pi)          # rad/s

Q_HOME = np.array([-np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])


def dh_matrix(a, alpha, d, theta):
    """Matriz homogênea de um elo na convenção DH padrão."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ])


def fkine_frames(q, dh=DH):
    """Lista [T_0^0, T_0^1, …, T_0^6] — usada pela jacobiana."""
    frames = [np.eye(4)]
    T = np.eye(4)
    for i in range(6):
        a, alpha, d = dh[i]
        T = T @ dh_matrix(a, alpha, d, q[i] + OFFSET[i])
        frames.append(T)
    return frames


def fkine(q, dh=DH):
    """Cinemática direta: q (6,) → T_0^6 (4×4)."""
    return fkine_frames(q, dh)[-1]


def dentro_dos_limites(q, tol=1e-9):
    return bool(np.all(q >= Q_MIN - tol) and np.all(q <= Q_MAX + tol))


def erro_orientacao_graus(R_a, R_b):
    """Ângulo (graus) da rotação relativa R_aᵀ R_b."""
    c = (np.trace(R_a.T @ R_b) - 1.0) / 2.0
    return np.degrees(np.arccos(np.clip(c, -1.0, 1.0)))
