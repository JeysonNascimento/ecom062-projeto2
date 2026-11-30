"""Núcleo comum dos cenários: perfil de velocidade, laço de controle no MuJoCo,
registro do que foi MEDIDO no simulador, figura de três painéis e vídeo lado a lado."""
import csv
import os

import numpy as np

from cinematica.ikine import erro_pose
from cinematica.jacobiana import jacobiana
from cinematica.manipulabilidade import indices
from cinematica.ur5e import NOMES_JUNTAS, Q_MAX, Q_MIN, QD_MAX, erro_orientacao_graus

FIG = os.path.join(os.path.dirname(__file__), "..", "figuras")


# ------------------------------------------------------------------ trajetórias
def perfil_trapezoidal(t, L, v_max, a_max):
    """s(t), ṡ(t) para percorrer L com velocidade máxima v_max e aceleração a_max.
    Se L for curto demais, vira triangular. Retorna (s, ṡ, duração)."""
    t_a = v_max / a_max
    if a_max * t_a**2 > L:                      # triangular
        t_a = np.sqrt(L / a_max)
        v_max = a_max * t_a
    t_c = (L - a_max * t_a**2) / v_max
    T = 2 * t_a + t_c
    if t <= 0:
        return 0.0, 0.0, T
    if t < t_a:
        return 0.5 * a_max * t**2, a_max * t, T
    if t < t_a + t_c:
        return 0.5 * a_max * t_a**2 + v_max * (t - t_a), v_max, T
    if t < T:
        tr = T - t
        return L - 0.5 * a_max * tr**2, a_max * tr, T
    return L, 0.0, T


def reta(p0, p1, R, v_max, a_max, t_inicio=0.0):
    """Referência x_d(t): reta p0→p1 com orientação R fixa e perfil trapezoidal."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    L = np.linalg.norm(p1 - p0)
    u = (p1 - p0) / L

    def ref(t):
        s, sd, _ = perfil_trapezoidal(t - t_inicio, L, v_max, a_max)
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = p0 + s * u
        return T, np.concatenate([sd * u, np.zeros(3)])

    ref.duracao = t_inicio + perfil_trapezoidal(0, L, v_max, a_max)[2]
    return ref


# ------------------------------------------------------------------ simulação
def simular(sim, ctrl, q0, ref, duracao, fps_video=0, renderizador=None, rastro=True,
            atualiza_cena=None, rastros_extra=None):
    """Laço de controle a 1/dt Hz (500 Hz). A cada passo:
       q (medido) → controlador → q̇_cmd → atuadores de velocidade → mj_step.
    Registra o que foi MEDIDO no MuJoCo (q, q̇, pose e velocidade do site).
    atualiza_cena(sim, t, T_site): hook para mover objetos da cena (ex.: peça na esteira).
    rastros_extra(t): lista de rastros adicionais [(pontos, rgba, raio), …] desenhados no vídeo."""
    sim.reset(q0)
    dt = sim.dt
    n = int(round(duracao / dt))
    L = {k: [] for k in ("t", "q", "qd", "qd_cmd", "qd_bruto", "p_d", "p", "v_d", "v", "e_pos",
                         "e_rot", "w", "sigma_min", "kappa", "fator", "lam", "lim_pos")}
    quadros, pts_rastro = [], []
    prox_quadro = 0.0
    for k in range(n + 1):
        t = k * dt
        q = sim.q()
        T_d, v_d = ref(t)
        qd_cmd, info = ctrl(q, T_d, v_d)
        sim.comanda_velocidade(qd_cmd)
        sim.move_alvo(T_d[:3, 3])

        # ---- medições (simulador) ----
        Ts = sim.pose_site()
        if atualiza_cena is not None:
            atualiza_cena(sim, t, Ts)
        J = jacobiana(q)
        ind = indices(J)
        L["t"].append(t); L["q"].append(q); L["qd"].append(sim.qd())
        L["qd_cmd"].append(qd_cmd); L["qd_bruto"].append(info["qd_bruto"])
        L["p_d"].append(T_d[:3, 3].copy()); L["p"].append(Ts[:3, 3].copy())
        L["v_d"].append(v_d[:3].copy()); L["v"].append(sim.vel_site()[:3])
        L["e_pos"].append(np.linalg.norm(T_d[:3, 3] - Ts[:3, 3]))
        L["e_rot"].append(erro_orientacao_graus(T_d[:3, :3], Ts[:3, :3]))
        L["w"].append(ind["w"]); L["sigma_min"].append(ind["sigma_min"]); L["kappa"].append(ind["kappa"])
        L["fator"].append(info["fator_escala"]); L["lam"].append(info["lam"])
        L["lim_pos"].append(info["lim_pos"].any())

        if renderizador is not None and fps_video and t >= prox_quadro - 1e-9:
            if rastro:
                pts_rastro.append(Ts[:3, 3].copy())
            rs = [(pts_rastro[::2],)] if rastro else []
            if rastros_extra is not None:
                rs += rastros_extra(t)
            quadros.append(renderizador.quadro(rastros=rs))
            prox_quadro += 1.0 / fps_video
        sim.passo()
    log = {k: np.array(v) for k, v in L.items()}
    log["quadros"] = quadros
    return log


def salvar_csv(log, nome):
    os.makedirs(FIG, exist_ok=True)
    cab = (["t"] + [f"q{i+1}" for i in range(6)] + [f"qd{i+1}" for i in range(6)]
           + [f"qd_cmd{i+1}" for i in range(6)] + [f"qd_bruto{i+1}" for i in range(6)]
           + ["xd", "yd", "zd", "x", "y", "z", "vxd", "vyd", "vzd", "vx", "vy", "vz",
              "e_pos_m", "e_rot_graus", "w", "sigma_min", "kappa", "fator_escala", "lambda", "lim_pos"])
    M = np.column_stack([log["t"], log["q"], log["qd"], log["qd_cmd"], log["qd_bruto"], log["p_d"], log["p"],
                         log["v_d"], log["v"], log["e_pos"], log["e_rot"], log["w"], log["sigma_min"],
                         log["kappa"], log["fator"], log["lam"], log["lim_pos"]])
    caminho = os.path.join(FIG, f"{nome}.csv")
    with open(caminho, "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(cab)
        wr.writerows(np.round(M, 7).tolist())
    return caminho


def resumo(log, nome=""):
    i_s = int(np.argmin(log["sigma_min"]))
    r = {
        "e_pos_max_mm": 1e3 * log["e_pos"].max(),
        "e_pos_rms_mm": 1e3 * np.sqrt(np.mean(log["e_pos"] ** 2)),
        "e_rot_max_graus": log["e_rot"].max(),
        "qd_max_medido_graus_s": np.degrees(np.abs(log["qd"]).max()),
        "qd_max_bruto_graus_s": np.degrees(np.abs(log["qd_bruto"]).max()),
        "tempo_com_escalonamento_s": float(np.sum(log["fator"] > 1.0) * (log["t"][1] - log["t"][0])),
        "sigma_min_min": float(log["sigma_min"].min()),
        "t_sigma_min": float(log["t"][i_s]),
        "w_min": float(log["w"].min()),
    }
    if nome:
        print(f"[{nome}] " + " | ".join(f"{k}={v:.4g}" for k, v in r.items()))
    return r


# ------------------------------------------------------------------ figura de 3 painéis
CORES = [f"C{i}" for i in range(6)]


def instantes_criticos(log):
    """Instantes marcados nos três painéis: σ_min mínimo, erro máximo, início/fim de escalonamento."""
    t = log["t"]
    marcas = [(t[np.argmin(log["sigma_min"])], "σ_min mínimo", "m"),
              (t[np.argmax(log["e_pos"])], "erro máximo", "r")]
    esc = log["fator"] > 1.0
    if esc.any():
        idx = np.flatnonzero(np.diff(esc.astype(int)))
        if esc[0]:
            idx = np.r_[-1, idx]
        for j in idx[:4]:
            marcas.append((t[j + 1], "liga/desliga escalonamento de q̇", "0.4"))
    return marcas


def figura_tres_paineis(log, titulo, caminho, marcas=None, xlim=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = log["t"]
    marcas = instantes_criticos(log) if marcas is None else marcas
    fig, ax = plt.subplots(6, 1, figsize=(12, 15.5), sharex=True,
                           gridspec_kw={"height_ratios": [1.1, 1.1, 1.1, 0.8, 0.9, 0.9], "hspace": 0.28})
    fig.subplots_adjust(top=0.95, bottom=0.04, left=0.08, right=0.92)
    # ---------------- (1) JUNTAS
    a = ax[0]
    for i in range(6):
        a.plot(t, np.degrees(log["q"][:, i]), color=CORES[i], lw=1.6, label=f"q{i+1} {NOMES_JUNTAS[i]}")
    for v in sorted({*np.degrees(Q_MAX).round(1), *np.degrees(Q_MIN).round(1)}):
        a.axhline(v, color="k", ls="--", lw=0.8)
    a.text(t[0], np.degrees(Q_MAX[2]), " limite q3 (±180°)", va="bottom", fontsize=7)
    a.text(t[0], np.degrees(Q_MAX[0]), " limite q1,q2,q4–q6 (±360°)", va="top", fontsize=7)
    a.set_ylim(-380, 380)
    a.set_ylabel("q [°]")
    a.legend(ncol=6, fontsize=7, loc="lower center")
    a.set_title("① JUNTAS — posição medida no MuJoCo", loc="left", fontsize=10, fontweight="bold")

    a = ax[1]
    for i in range(6):
        a.plot(t, np.degrees(log["qd"][:, i]), color=CORES[i], lw=1.4)
    a.axhline(np.degrees(QD_MAX[0]), color="k", ls="--", lw=0.8)
    a.axhline(-np.degrees(QD_MAX[0]), color="k", ls="--", lw=0.8, label="limite ±180°/s")
    esc = log["fator"] > 1
    if esc.any():
        a.fill_between(t, -200, 200, where=esc, color="orange", alpha=0.2, label="q̇ escalonado (limite atingido)")
    a.set_ylim(-200, 200)
    a.set_ylabel("q̇ medido [°/s]")
    a.legend(fontsize=7, loc="lower right")

    # ---------------- (2) EFETUADOR
    a = ax[2]
    for j, c in enumerate("xyz"):
        a.plot(t, log["p_d"][:, j], "--", color=CORES[j], lw=1.4, label=f"{c} desejado")
        a.plot(t, log["p"][:, j], "-", color=CORES[j], lw=2.2, alpha=0.6, label=f"{c} medido")
    a.set_ylabel("posição [m]")
    a.legend(ncol=6, fontsize=7, loc="best")
    a.set_title("② EFETUADOR (flange) — desejado × medido no MuJoCo", loc="left", fontsize=10, fontweight="bold")

    a = ax[3]
    a.plot(t, np.linalg.norm(log["v_d"], axis=1), "k--", lw=1.4, label="‖v‖ desejada")
    a.plot(t, np.linalg.norm(log["v"], axis=1), "C0", lw=2, alpha=0.7, label="‖v‖ medida")
    a.set_ylabel("‖v‖ [m/s]")
    a.legend(fontsize=7, loc="upper right")

    a = ax[4]
    a.plot(t, 1e3 * log["e_pos"], "C3", lw=1.6, label="‖e_pos‖ [mm]")
    a.set_ylabel("‖e_pos‖ [mm]", color="C3")
    b = a.twinx()
    b.plot(t, log["e_rot"], "C4", lw=1.2, label="e_rot [°]")
    b.set_ylabel("e_rot [°]", color="C4")
    a.set_ylim(bottom=0); b.set_ylim(bottom=0)
    h1, l1 = a.get_legend_handles_labels(); h2, l2 = b.get_legend_handles_labels()
    a.legend(h1 + h2, l1 + l2, fontsize=7, loc="upper right")

    # ---------------- (3) MANIPULABILIDADE
    a = ax[5]
    a.plot(t, log["w"], "C2", lw=2, label="w = √det(JJᵀ)")
    a.set_ylabel("w", color="C2")
    b = a.twinx()
    b.plot(t, log["sigma_min"], "C1", lw=1.6, label="σ_min")
    b.set_ylabel("σ_min", color="C1")
    a.set_ylim(bottom=0); b.set_ylim(bottom=0)
    a.set_title("③ MANIPULABILIDADE — calculada com o q medido", loc="left", fontsize=10, fontweight="bold")
    a.set_xlabel("tempo [s]")
    h1, l1 = a.get_legend_handles_labels(); h2, l2 = b.get_legend_handles_labels()
    a.legend(h1 + h2, l1 + l2, fontsize=7, loc="upper right")

    vistos = set()
    for tm, rot, cor in marcas:
        for aa in ax:
            aa.axvline(tm, color=cor, ls=":", lw=1.5)
        if rot not in vistos:
            ax[0].annotate(rot, (tm, 380), xytext=(2, -2), textcoords="offset points", fontsize=7, color=cor,
                           va="top", rotation=90)
            vistos.add(rot)
    for aa in ax:
        aa.grid(alpha=0.3)
    if xlim:
        ax[0].set_xlim(*xlim)
    fig.suptitle(titulo, fontsize=12, y=0.985)
    fig.savefig(caminho, dpi=110)
    plt.close(fig)
    return caminho
