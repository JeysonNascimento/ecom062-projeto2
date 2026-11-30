"""Cinemática inversa do UR5e.

1) ANALÍTICA (geométrica) — o UR não tem punho esférico, mas tem 3 eixos paralelos (2, 3, 4),
   o que permite solução fechada (Hawkins, 2013). Até 8 soluções, indexadas por 3 "braços":
       ombro  (θ1: esquerda / direita)       → sinal ± em θ1
       punho  (θ5: para cima / para baixo)   → sinal ± em θ5
       cotovelo (θ3: acima / abaixo)         → sinal ± em θ3
2) NUMÉRICA — Newton-Raphson amortecido (DLS iterativo) com a jacobiana geométrica.

`ikine(T_d, q_ref)` usa a analítica, mantém só soluções dentro dos limites e escolhe a mais
próxima de q_ref (continuidade do movimento). Se nenhuma existir, levanta `IKErro` com o motivo —
nunca devolve lixo em silêncio.
"""
import itertools

import numpy as np

from .jacobiana import jacobiana
from .ur5e import DH, OFFSET, Q_MAX, Q_MIN, dh_matrix, fkine, fkine_frames


class IKErro(Exception):
    """Pose inalcançável ou sem solução dentro dos limites de junta."""


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def ikine_analitica(T_d, dh=DH, tol=1e-10):
    """Todas as soluções (até 8) em θ ∈ (−π, π]. Retorna lista de (q, rotulo)."""
    a2, a3 = dh[1, 0], dh[2, 0]
    d1, d4, d5, d6 = dh[0, 2], dh[3, 2], dh[4, 2], dh[5, 2]
    alphas = dh[:, 1]
    R, p = T_d[:3, :3], T_d[:3, 3]

    # centro do punho "5": recua d6 ao longo do eixo z da ferramenta
    p05 = p - d6 * R[:, 2]
    r = np.hypot(p05[0], p05[1])
    if r < abs(d4) - tol:
        raise IKErro(f"inalcançável: centro do punho a {r*1e3:.1f} mm do eixo 1 (< d4 = {d4*1e3:.1f} mm)")
    psi = np.arctan2(p05[1], p05[0])
    phi = np.arccos(np.clip(d4 / r, -1, 1))

    sols = []
    for s1, s5, s3 in itertools.product((1, -1), (1, -1), (1, -1)):
        t1 = psi + s1 * phi + np.pi / 2
        c1, sn1 = np.cos(t1), np.sin(t1)
        # θ5 a partir da componente de p ao longo do eixo z1
        c5 = (p[0] * sn1 - p[1] * c1 - d4) / d6
        if abs(c5) > 1 + 1e-9:
            continue
        t5 = s5 * np.arccos(np.clip(c5, -1, 1))
        sn5 = np.sin(t5)
        # θ6 (indeterminado se sinθ5 = 0 → singularidade de punho; escolhemos θ6 = 0)
        Ti = np.linalg.inv(T_d)
        X, Y = Ti[:3, 0], Ti[:3, 1]
        if abs(sn5) < 1e-9:
            t6 = 0.0
        else:
            t6 = np.arctan2((-X[1] * sn1 + Y[1] * c1) / sn5, (X[0] * sn1 - Y[0] * c1) / sn5)
        # problema planar 2R para θ2, θ3
        T01 = dh_matrix(0, alphas[0], d1, t1)
        T45 = dh_matrix(0, alphas[4], d5, t5)
        T56 = dh_matrix(0, alphas[5], d6, t6)
        T14 = np.linalg.inv(T01) @ T_d @ np.linalg.inv(T45 @ T56)
        p13 = T14[:3, 3] - d4 * T14[:3, 1]
        L = np.hypot(p13[0], p13[1])
        c3 = (L**2 - a2**2 - a3**2) / (2 * a2 * a3)
        if abs(c3) > 1 + 1e-9:
            continue
        t3 = s3 * np.arccos(np.clip(c3, -1, 1))
        t2 = np.arctan2(p13[1], p13[0]) - np.arctan2(a3 * np.sin(t3), a2 + a3 * np.cos(t3))
        T13 = dh_matrix(a2, alphas[1], 0, t2) @ dh_matrix(a3, alphas[2], 0, t3)
        T34 = np.linalg.inv(T13) @ T14
        t4 = np.arctan2(T34[1, 0], T34[0, 0])
        q = _wrap(np.array([t1, t2, t3, t4, t5, t6]) - OFFSET)
        rotulo = ("ombro_" + ("esq" if s1 > 0 else "dir")
                  + "/punho_" + ("cima" if s5 > 0 else "baixo")
                  + "/cotovelo_" + ("cima" if s3 > 0 else "baixo"))
        sols.append((q, rotulo))
    if not sols:
        raise IKErro("inalcançável: fora do espaço de trabalho (lei dos cossenos sem solução)")
    return sols


def _ajusta_aos_limites(q, q_ref):
    """Cada junta tem faixa de até ±2π: escolhe q_i + 2πk dentro do limite e mais perto de q_ref."""
    out = np.empty(6)
    for i in range(6):
        cands = [q[i] + 2 * np.pi * k for k in (-2, -1, 0, 1, 2)]
        cands = [c for c in cands if Q_MIN[i] - 1e-9 <= c <= Q_MAX[i] + 1e-9]
        if not cands:
            return None
        out[i] = min(cands, key=lambda c: abs(c - q_ref[i]))
    return out


def acima_do_chao(q, z_min=0.06, dh=DH):
    """Verificação aproximada de colisão com o chão: origens dos referenciais {2}…{6}
    (cotovelo, punhos e flange) acima de z_min."""
    return all(T[2, 3] > z_min for T in fkine_frames(q, dh)[2:])


def ikine(T_d, q_ref=None, dh=DH, retornar_todas=False, evitar_chao=False):
    """IK com seleção: dentre as soluções analíticas que respeitam os limites de junta
    (e, se pedido, não atravessam o chão), devolve a mais próxima de q_ref."""
    q_ref = np.zeros(6) if q_ref is None else np.asarray(q_ref, float)
    validas = []
    for q, rot in ikine_analitica(T_d, dh):
        qa = _ajusta_aos_limites(q, q_ref)
        if qa is not None and (not evitar_chao or acima_do_chao(qa, dh=dh)):
            validas.append((qa, rot))
    if not validas:
        raise IKErro("há solução geométrica, mas nenhuma respeita os limites de junta"
                     + (" / o chão" if evitar_chao else ""))
    validas.sort(key=lambda s: np.linalg.norm(s[0] - q_ref))
    return validas if retornar_todas else validas[0][0]


def erro_pose(T_d, T):
    """Erro 6D [e_p; e_o] no referencial da base: e_o = log(R_d Rᵀ) como vetor de rotação."""
    e_p = T_d[:3, 3] - T[:3, 3]
    R_err = T_d[:3, :3] @ T[:3, :3].T
    c = np.clip((np.trace(R_err) - 1) / 2, -1, 1)
    ang = np.arccos(c)
    if ang < 1e-9:
        e_o = np.zeros(3)
    elif np.pi - ang < 1e-6:
        # caso degenerado (180°): eixo pelo maior elemento da diagonal
        k = np.argmax(np.diag(R_err))
        ax = (R_err[:, k] + np.eye(3)[k]) / np.sqrt(2 * (1 + R_err[k, k]))
        e_o = ang * ax
    else:
        e_o = ang / (2 * np.sin(ang)) * np.array(
            [R_err[2, 1] - R_err[1, 2], R_err[0, 2] - R_err[2, 0], R_err[1, 0] - R_err[0, 1]])
    return np.concatenate([e_p, e_o])


def ikine_numerica(T_d, q0, dh=DH, lam=0.01, tol=1e-10, max_iter=100, passo_max=0.5,
                   reinicios=10, seed=0):
    """Newton-Raphson amortecido: Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e, com ‖Δq‖ ≤ passo_max.
    Para em ‖e‖ < tol. Se não convergir em max_iter, reinicia de um chute aleatório
    (até `reinicios` vezes). Retorna (q, sucesso, iterações_totais)."""
    rng = np.random.default_rng(seed)
    q_ini = np.array(q0, float)
    total = 0
    for _ in range(reinicios + 1):
        q = q_ini.copy()
        for _k in range(max_iter):
            total += 1
            e = erro_pose(T_d, fkine(q, dh))
            if np.linalg.norm(e) < tol:
                return q, True, total
            J = jacobiana(q, dh)
            dq = J.T @ np.linalg.solve(J @ J.T + lam**2 * np.eye(6), e)
            n = np.linalg.norm(dq)
            if n > passo_max:
                dq *= passo_max / n
            q = np.clip(q + dq, Q_MIN, Q_MAX)
        q_ini = rng.uniform(-np.pi, np.pi, 6)
    return q, False, total
