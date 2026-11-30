"""Índices de manipulabilidade a partir dos valores singulares de J."""
import numpy as np


def indices(J):
    """Retorna dict com w = sqrt(det(J Jᵀ)), σ_min, σ_max e κ = σ_max/σ_min."""
    s = np.linalg.svd(J, compute_uv=False)
    w = float(np.prod(s))                      # = sqrt(det(J Jᵀ)) para J quadrada ou larga
    smin, smax = float(s[-1]), float(s[0])
    kappa = smax / smin if smin > 1e-12 else np.inf
    return {"w": w, "sigma_min": smin, "sigma_max": smax, "kappa": kappa, "sigmas": s}


def elipsoide_velocidade_linear(J, n=30):
    """Superfície {v = J_v q̇ : ‖q̇‖ = 1}. Eixos = autovetores de J_v J_vᵀ,
    semi-eixos = valores singulares de J_v. Retorna (X, Y, Z, semi_eixos, direções)."""
    Jv = J[:3, :]
    U, s, _ = np.linalg.svd(Jv)
    u, v = np.meshgrid(np.linspace(0, 2 * np.pi, n), np.linspace(0, np.pi, n))
    esfera = np.stack([np.cos(u) * np.sin(v), np.sin(u) * np.sin(v), np.cos(v)])  # 3×n×n
    pts = np.einsum("ij,jkl->ikl", U @ np.diag(s), esfera)
    return pts[0], pts[1], pts[2], s, U


def elipsoide_linear_orientacao_fixa(J, n=30):
    """Velocidades lineares alcançáveis com ‖q̇‖ = 1 MANTENDO a orientação (ω = 0).
    Com J 6×6 invertível: q̇ = M v, M = (J⁻¹)[:, :3]  →  elipsoide vᵀ (MᵀM) v = 1.
    Semi-eixos = 1/σ_i(M); direções = vetores singulares direitos de M.
    Retorna (X, Y, Z, semi_eixos, direções) — mesmo formato de elipsoide_velocidade_linear."""
    M = np.linalg.inv(J)[:, :3]
    _, sM, Vt = np.linalg.svd(M)
    s = 1.0 / sM
    U = Vt.T
    u, v = np.meshgrid(np.linspace(0, 2 * np.pi, n), np.linspace(0, np.pi, n))
    esfera = np.stack([np.cos(u) * np.sin(v), np.sin(u) * np.sin(v), np.cos(v)])
    pts = np.einsum("ij,jkl->ikl", U @ np.diag(s), esfera)
    return pts[0], pts[1], pts[2], s, U
