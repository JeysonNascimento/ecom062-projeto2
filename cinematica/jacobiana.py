"""Cinemática diferencial do UR5e.

Jacobiana **geométrica** 6×6 expressa no referencial da base {0} (= mundo),
para a velocidade do ponto de origem do flange {6}:

    [v; ω] = J(q) q̇ ,   J_i = [ z_{i-1} × (p_6 − p_{i-1}) ;  z_{i-1} ]   (juntas rotativas)

v = velocidade linear da origem de {6}; ω = velocidade angular do flange; ambas em {0}.
"""
import numpy as np

from .ur5e import DH, fkine, fkine_frames


def jacobiana(q, dh=DH):
    frames = fkine_frames(q, dh)
    p_e = frames[-1][:3, 3]
    J = np.zeros((6, 6))
    for i in range(6):
        z = frames[i][:3, 2]
        p = frames[i][:3, 3]
        J[:3, i] = np.cross(z, p_e - p)
        J[3:, i] = z
    return J


def vee(S):
    return np.array([S[2, 1], S[0, 2], S[1, 0]])


def jacobiana_diferencas_finitas(q, h=1e-6, dh=DH):
    """J por diferenças finitas centrais da fkine.
    Linear: ∂p/∂q_i.  Angular: ω_i = vee( (∂R/∂q_i) Rᵀ )."""
    J = np.zeros((6, 6))
    T0 = fkine(q, dh)
    for i in range(6):
        dq = np.zeros(6)
        dq[i] = h
        Tp, Tm = fkine(q + dq, dh), fkine(q - dq, dh)
        J[:3, i] = (Tp[:3, 3] - Tm[:3, 3]) / (2 * h)
        dR = (Tp[:3, :3] - Tm[:3, :3]) / (2 * h)
        J[3:, i] = vee(dR @ T0[:3, :3].T)
    return J


def det_analitico(q, dh=DH):
    """det J em forma fechada (para o UR, com a2, a3, d5 do DH):
        det J = a2·a3·sin(q3)·sin(q5)·( a2·cos(q2) + a3·cos(q2+q3) + d5·sin(q2+q3+q4) )
    Cada fator nulo é uma família de singularidades (ver Parte C)."""
    a2, a3, d5 = dh[1, 0], dh[2, 0], dh[4, 2]
    q2, q3, q4, q5 = q[1], q[2], q[3], q[4]
    return a2 * a3 * np.sin(q3) * np.sin(q5) * (
        a2 * np.cos(q2) + a3 * np.cos(q2 + q3) + d5 * np.sin(q2 + q3 + q4))


def fatores_singulares(q, dh=DH):
    """Os três fatores de det J: (cotovelo, punho, ombro)."""
    a2, a3, d5 = dh[1, 0], dh[2, 0], dh[4, 2]
    q2, q3, q4, q5 = q[1], q[2], q[3], q[4]
    return (np.sin(q3), np.sin(q5),
            a2 * np.cos(q2) + a3 * np.cos(q2 + q3) + d5 * np.sin(q2 + q3 + q4))
