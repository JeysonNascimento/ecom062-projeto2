"""Controle cinemático de velocidade (resolved-rate) em malha fechada:

    q̇ = J⁺(q) · ( ẋ_d + K (x_d − x) )

com J⁺ = pseudo-inversa pura  ou  DLS (damped least squares):
    J⁺_DLS = Jᵀ (J Jᵀ + λ² I)⁻¹,   λ² = λ_max² · (1 − (σ_min/ε)²)  se σ_min < ε,  senão 0
(amortecimento variável: só "liga" perto da singularidade — Nakamura/Chiaverini).

Tratamento de limites (nesta ordem):
  1. limite de POSIÇÃO: se q_i está a menos de `margem` do limite e q̇_i aponta para fora → q̇_i = 0;
  2. limite de VELOCIDADE: ESCALONAMENTO uniforme  q̇ ← q̇ / max_i(|q̇_i| / q̇max_i)  se > 1.
     Escalonar (em vez de saturar junta a junta) preserva a DIREÇÃO do movimento da ferramenta:
     o robô fica mais lento, mas não sai da reta.
"""
from dataclasses import dataclass, field

import numpy as np

from .ikine import erro_pose
from .jacobiana import jacobiana
from .manipulabilidade import indices
from .ur5e import DH, Q_MAX, Q_MIN, QD_MAX, fkine


def pinv_pura(J, **_):
    return np.linalg.pinv(J, rcond=1e-15), 0.0


def pinv_dls(J, lam_max=0.08, eps=0.06):
    s = np.linalg.svd(J, compute_uv=False)
    smin = s[-1]
    lam2 = lam_max**2 * (1 - (smin / eps) ** 2) if smin < eps else 0.0
    m = J.shape[0]
    return J.T @ np.linalg.inv(J @ J.T + lam2 * np.eye(m)), float(np.sqrt(lam2))


@dataclass
class ControladorRR:
    Kp: float = 5.0            # ganho de posição [1/s]
    Ko: float = 5.0            # ganho de orientação [1/s]
    metodo: str = "dls"        # "pinv" | "dls"
    lam_max: float = 0.08
    eps: float = 0.06
    margem_pos: float = np.radians(2)
    dh: np.ndarray = field(default_factory=lambda: DH.copy())

    def __call__(self, q, T_d, v_d):
        """q medido, T_d (pose desejada 4×4), v_d = [ṗ_d; ω_d] (6,).
        Retorna q̇ a comandar e um dict de diagnóstico."""
        T = fkine(q, self.dh)
        e = erro_pose(T_d, T)
        J = jacobiana(q, self.dh)
        u = v_d + np.concatenate([self.Kp * e[:3], self.Ko * e[3:]])
        if self.metodo == "pinv":
            Jp, lam = pinv_pura(J)
        else:
            Jp, lam = pinv_dls(J, self.lam_max, self.eps)
        qd_bruto = Jp @ u

        qd = qd_bruto.copy()
        # 1) limites de posição
        perto_max = (q > Q_MAX - self.margem_pos) & (qd > 0)
        perto_min = (q < Q_MIN + self.margem_pos) & (qd < 0)
        lim_pos = perto_max | perto_min
        qd[lim_pos] = 0.0
        # 2) limite de velocidade por escalonamento
        fator = float(np.max(np.abs(qd) / QD_MAX))
        if fator > 1.0:
            qd = qd / fator
        ind = indices(J)
        return qd, {
            "e": e, "qd_bruto": qd_bruto, "fator_escala": max(fator, 1.0), "lim_pos": lim_pos,
            "lam": lam, "w": ind["w"], "sigma_min": ind["sigma_min"], "kappa": ind["kappa"],
        }
