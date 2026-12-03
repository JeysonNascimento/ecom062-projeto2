"""Parte C — cinemática diferencial.

1. J geométrica (6×6, referencial da base = mundo, ponto = origem do flange) validada contra
   (a) diferenças finitas da fkine e (b) a jacobiana do próprio MuJoCo (mj_jacSite).
2. Singularidades a partir de  det J = a2·a3·sin q3·sin q5·(a2 cos q2 + a3 cos(q2+q3) + d5 sin(q2+q3+q4))
   — uma configuração de cada família é renderizada no MuJoCo com a direção que "some" (u_min).
3. Manipulabilidade: mapa de w em dois planos de juntas, com as curvas singulares marcadas,
   e elipsoides de velocidade linear em 3 configurações.

    python -m testes.parteC_jacobiana
"""
import csv
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from cinematica.jacobiana import (det_analitico, fatores_singulares, jacobiana,
                                  jacobiana_diferencas_finitas)
from cinematica.manipulabilidade import (elipsoide_linear_orientacao_fixa,
                                        elipsoide_velocidade_linear, indices)
from cinematica.ur5e import DH, Q_MAX, Q_MIN, fkine, fkine_frames

SAIDA = os.path.join(os.path.dirname(__file__), "..", "figuras")
a2, a3, d5 = DH[1, 0], DH[2, 0], DH[4, 2]


# ---------------------------------------------------------------- 1. validação
def valida_jacobiana():
    from simulacao.sim import CENA_ORIGINAL, SimUR5e
    sim = SimUR5e(CENA_ORIGINAL)
    rng = np.random.default_rng(3)
    linhas = []
    for k in range(20):
        q = rng.uniform(Q_MIN, Q_MAX)
        J = jacobiana(q)
        Jfd = jacobiana_diferencas_finitas(q)
        sim.posiciona(q)
        Jmj = sim.jacobiana_mujoco()
        ddet = abs(np.linalg.det(J) - det_analitico(q))
        linhas.append([k, np.abs(J - Jfd).max(), np.abs(J - Jmj).max(), ddet])
    a = np.array(linhas)
    print(f"J × diferenças finitas : erro máx {a[:, 1].max():.2e}")
    print(f"J × MuJoCo (mj_jacSite) : erro máx {a[:, 2].max():.2e}")
    print(f"det J × fórmula fechada : erro máx {a[:, 3].max():.2e}")
    with open(os.path.join(SAIDA, "parteC_jacobiana_validacao.csv"), "w", newline="") as f:
        csv.writer(f).writerows([["config", "max_abs_J_menos_Jfd", "max_abs_J_menos_Jmujoco",
                                  "abs_det_menos_formula"]] + linhas)


# ---------------------------------------------------------------- 2. singularidades
def config_ombro():
    """Configuração com o fator de ombro nulo. Escolhe q2 e resolve q3 tal que a2c2 + a3c23 = 0
    (centro do punho sobre o eixo 1 projetado) e q4 tal que sin(q2+q3+q4) = 0."""
    q2 = -1.9
    q23 = -np.arccos(-a2 * np.cos(q2) / a3)
    return np.array([0.3, q2, q23 - q2, -q23, -1.2, 0.3])


SINGULARES = {
    "cotovelo (q3 = 0)": (np.array([0.3, -0.6, 0.0, -1.0, -1.4, 0.3]), "fronteira",
                          "braço esticado: alcance máximo; a ferramenta não consegue se afastar mais da base"),
    "punho (q5 = 0)": (np.array([0.3, -1.2, 1.5, -1.9, 0.0, 0.3]), "interna",
                       "eixo 6 paralelo aos eixos 2, 3 e 4: uma rotação da ferramenta deixa de ser possível"),
    "ombro (a2c2 + a3c23 + d5 s234 = 0)": (config_ombro(), "interna",
                                            "ponto do punho sobre o plano dos eixos 1 e 2: "
                                            "um movimento lateral do punho some"),
}


def singularidades():
    import mujoco

    from simulacao.render import Renderizador, camera
    from simulacao.sim import CENA_ORIGINAL, SimUR5e

    sim = SimUR5e(CENA_ORIGINAL)
    ren = Renderizador(sim, 520, 520, camera(lookat=(-0.15, -0.05, 0.4), distancia=1.9, azimute=120))
    fig, axs = plt.subplots(1, 3, figsize=(16, 6.4))
    linhas = []
    print("\nSingularidades:")
    for ax, (nome, (q, tipo, fis)) in zip(axs, SINGULARES.items()):
        J = jacobiana(q)
        U, s, Vt = np.linalg.svd(J)
        u = U[:, -1]                           # direção do espaço da tarefa que "some"
        v_lin, v_ang = u[:3], u[3:]
        T = fkine(q)
        sim.posiciona(q)
        setas = []
        if np.linalg.norm(v_lin) > 0.1:
            setas.append((T[:3, 3], 0.3 * v_lin / np.linalg.norm(v_lin), (1, 0.15, 0.15, 1)))
        if np.linalg.norm(v_ang) > 0.1:
            setas.append((T[:3, 3], 0.3 * v_ang / np.linalg.norm(v_ang), (1, 0.85, 0.1, 1)))
        ax.imshow(ren.quadro(setas=setas))
        ax.axis("off")
        fat = fatores_singulares(q)
        ax.set_title(f"{nome} — {tipo}\nσ_min = {s[-1]:.1e}   det J = {np.linalg.det(J):.1e}\n"
                     f"u_min: v = {np.round(v_lin, 2)}, ω = {np.round(v_ang, 2)}\n{fis}",
                     fontsize=9)
        print(f"  {nome:38s} [{tipo}] σ_min={s[-1]:.1e} fatores={np.round(fat, 4)}  u_min v={np.round(v_lin, 2)} ω={np.round(v_ang, 2)}")
        linhas.append([nome, tipo] + [f"{v:.4f}" for v in np.degrees(q)] + [f"{s[-1]:.2e}"]
                      + [f"{x:.3f}" for x in u] + [fis])
    fig.suptitle("Parte C — singularidades do UR5e no MuJoCo. Seta vermelha: direção de velocidade LINEAR perdida; "
                 "seta amarela: eixo da velocidade ANGULAR perdida (vetor singular esquerdo u_min de J)", fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(os.path.join(SAIDA, "parteC_singularidades.png"), dpi=130)
    with open(os.path.join(SAIDA, "parteC_singularidades.csv"), "w", newline="") as f:
        csv.writer(f).writerows([["familia", "tipo"] + [f"q{i+1}_graus" for i in range(6)]
                                 + ["sigma_min", "u_vx", "u_vy", "u_vz", "u_wx", "u_wy", "u_wz",
                                    "interpretacao"]] + linhas)


# ---------------------------------------------------------------- 3. mapa de w
def mapa_w():
    n = 241
    fig, axs = plt.subplots(1, 2, figsize=(14, 5.6))
    # (a) plano q2 × q3  — singularidades de cotovelo e de ombro
    q2s = np.linspace(-np.pi, 0, n)
    q3s = np.linspace(-np.pi, np.pi, n)
    base = np.array([0.0, 0, 0, -np.pi / 2, -np.pi / 2, 0])
    W = np.zeros((n, n))
    F_ombro = np.zeros((n, n))
    for i, q3 in enumerate(q3s):
        for j, q2 in enumerate(q2s):
            q = base.copy(); q[1], q[2] = q2, q3
            W[i, j] = abs(det_analitico(q))
            F_ombro[i, j] = fatores_singulares(q)[2]
    ax = axs[0]
    im = ax.pcolormesh(np.degrees(q2s), np.degrees(q3s), W, shading="auto", cmap="viridis")
    fig.colorbar(im, ax=ax, label="w = |det J|  [m³]  (J 6×6 → √det(JJᵀ) = |det J|)")
    ax.contour(np.degrees(q2s), np.degrees(q3s), F_ombro, levels=[0], colors="r", linestyles="--", linewidths=1.8)
    for v in (-180, 0, 180):
        ax.axhline(v, color="w", ls="--", lw=1.8)
    ax.plot([], [], "w--", label="cotovelo: sin q3 = 0 (fronteira)")
    ax.plot([], [], "r--", label="ombro: a2c2+a3c23+d5s234 = 0 (interna)")
    ax.set(xlabel="q2 – ombro lift [°]", ylabel="q3 – cotovelo [°]",
           title="Mapa de w no plano (q2, q3)  —  q1 = 0, q4 = q5 = −90°, q6 = 0")
    ax.legend(loc="lower left", fontsize=8, framealpha=0.85)

    # (b) plano q3 × q5 — singularidades de cotovelo e de punho
    q5s = np.linspace(-np.pi, np.pi, n)
    base = np.array([0.0, -1.2, 0, -1.5, 0, 0])
    W2 = np.zeros((n, n))
    for i, q5 in enumerate(q5s):
        for j, q3 in enumerate(q3s):
            q = base.copy(); q[2], q[4] = q3, q5
            W2[i, j] = abs(det_analitico(q))
    ax = axs[1]
    im = ax.pcolormesh(np.degrees(q3s), np.degrees(q5s), W2, shading="auto", cmap="viridis")
    fig.colorbar(im, ax=ax, label="w = |det J|  [m³]")
    for v in (-180, 0, 180):
        ax.axvline(v, color="w", ls="--", lw=1.8)
        ax.axhline(v, color="orange", ls="--", lw=1.8)
    # o fator de ombro só depende de q2,q3,q4: aparece como retas verticais neste plano
    q3_om = [q3 for q3, a, b in zip(q3s[:-1], [fatores_singulares(np.r_[base[:2], x, base[3:]])[2] for x in q3s[:-1]],
                                    [fatores_singulares(np.r_[base[:2], x, base[3:]])[2] for x in q3s[1:]]) if a * b < 0]
    for v in q3_om:
        ax.axvline(np.degrees(v), color="r", ls="--", lw=1.8)
    ax.plot([], [], "w--", label="cotovelo: sin q3 = 0")
    ax.plot([], [], "--", color="orange", label="punho: sin q5 = 0 (interna)")
    ax.plot([], [], "r--", label="ombro (para q2 = −69°, q4 = −86°)")
    ax.set(xlabel="q3 – cotovelo [°]", ylabel="q5 – punho 2 [°]",
           title="Mapa de w no plano (q3, q5)  —  q1 = 0, q2 = −69°, q4 = −86°, q6 = 0")
    ax.legend(loc="lower left", fontsize=8, framealpha=0.85)
    fig.suptitle("Parte C — manipulabilidade w = √det(J Jᵀ): as regiões escuras são as singularidades "
                 "previstas pela fatoração de det J", fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(SAIDA, "parteC_mapa_w.png"), dpi=130)
    np.savetxt(os.path.join(SAIDA, "parteC_mapa_w_q2q3.csv"), W, delimiter=",",
               header="linhas: q3 de -180 a 180 graus; colunas: q2 de -180 a 0 graus; valores: w")
    print("\nmapa de w → figuras/parteC_mapa_w.png")


# ---------------------------------------------------------------- 4. elipsoides
def elipsoides():
    cfgs = {
        "bem condicionada (q3 = 90°)": np.array([0.0, -1.3, np.radians(90), -1.5, -1.57, 0]),
        "intermediária (q3 = 30°)": np.array([0.0, -0.9, np.radians(30), -1.5, -1.57, 0]),
        "perto da singularidade (q3 = 3°)": np.array([0.0, -0.6, np.radians(3), -1.5, -1.57, 0]),
    }
    fig = plt.figure(figsize=(16, 5.8))
    linhas = []
    for k, (nome, q) in enumerate(cfgs.items()):
        ax = fig.add_subplot(1, 3, k + 1, projection="3d")
        J = jacobiana(q)
        p = fkine(q)[:3, 3]
        esc = 0.5
        # (1) orientação fixa (ω = 0) — é o que as tarefas dos cenários exigem
        X, Y, Z, s, U = elipsoide_linear_orientacao_fixa(J)
        ax.plot_surface(p[0] + esc * X, p[1] + esc * Y, p[2] + esc * Z, color="C0", alpha=0.45, linewidth=0)
        # (2) orientação livre: J_v 3×6 (o punho pode ajudar) — só o contorno
        X2, Y2, Z2, s2, _ = elipsoide_velocidade_linear(J, n=16)
        ax.plot_wireframe(p[0] + esc * X2, p[1] + esc * Y2, p[2] + esc * Z2, color="0.6", lw=0.4, alpha=0.6)
        pts = np.array([T[:3, 3] for T in fkine_frames(q)])
        ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], "o-", color="0.25", lw=3, ms=4, label="braço (origens DH)")
        for i in range(3):
            d = esc * s[i] * U[:, i]
            ax.plot(*np.c_[p - d, p + d], color=f"C{i+1}", lw=2, label=f"semi-eixo {i+1}: {s[i]:.3f} m/s")
        w_fix, k_fix = np.prod(s), s.max() / s.min()
        w_v, k_v = np.prod(s2), s2.max() / s2.min()
        r = 0.35
        ax.set(xlim=(p[0] - r, p[0] + r), ylim=(p[1] - r, p[1] + r), zlim=(p[2] - r, p[2] + r),
               xlabel="x [m]", ylabel="y [m]", zlabel="z [m]")
        ax.set_box_aspect((1.2, 1.2, 1.2))
        ax.view_init(elev=15, azim=-60)
        ax.set_title(f"{nome}\nazul (ω = 0): vol ∝ {w_fix:.4f}, κ = {k_fix:.1f}\n"
                     f"arame (J_v 3×6, ω livre): w_v = {w_v:.4f}, κ = {k_v:.1f}", fontsize=9.5)
        ax.legend(fontsize=7, loc="upper right")
        linhas.append([nome] + [f"{v:.2f}" for v in np.degrees(q)]
                      + [f"{w_fix:.5f}", f"{k_fix:.2f}"] + [f"{x:.4f}" for x in s]
                      + [f"{w_v:.5f}", f"{k_v:.2f}"])
    fig.suptitle("Parte C — elipsoides de velocidade LINEAR do flange para ‖q̇‖ = 1 rad/s (escala ×0,5; zoom de ±35 cm no flange). "
                 "Com a orientação mantida (azul) o elipsoide achata perto do braço esticado: a direção radial some.\n"
                 "Com a orientação livre (arame, J_v 3×6) os punhos compensam e quase nada muda — "
                 "por isso a singularidade se define pela J 6×6", fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(os.path.join(SAIDA, "parteC_elipsoides.png"), dpi=130)
    with open(os.path.join(SAIDA, "parteC_elipsoides.csv"), "w", newline="") as f:
        csv.writer(f).writerows([["config"] + [f"q{i+1}_graus" for i in range(6)]
                                 + ["vol_omega0", "kappa_omega0", "semi1", "semi2", "semi3", "w_v_3x6", "kappa_v_3x6"]] + linhas)
    print("elipsoides → figuras/parteC_elipsoides.png")
    for l in linhas:
        print(f"  {l[0]:35s} ω=0: vol={l[7]} κ={l[8]} | J_v 3×6: w={l[12]} κ={l[13]}")


if __name__ == "__main__":
    os.makedirs(SAIDA, exist_ok=True)
    valida_jacobiana()
    singularidades()
    mapa_w()
    elipsoides()
