"""Cenário 3 — aplicação de cola em peça sobre ESTEIRA EM MOVIMENTO (conveyor tracking).

Aplicação (definida para o projeto, pois o Projeto 1 era opcional e não foi feito): célula com
esteira, mesa e caixas (`simulacao/celula.xml`). A peça (10×10 cm) passa a 0,08 m/s em +y.
O UR5e, com bico aplicador (ferramenta para baixo):
    A) espera parado acima da esteira;
    B) "sincroniza": transição suave (min-jerk) do ponto de espera até 7,5 cm acima da peça;
    C) deposita um cordão circular (r = 3,5 cm) SOBRE A PEÇA EM MOVIMENTO;
    D) recua para um ponto fixo.

Por que exige controle de velocidade: o alvo nunca para. A referência é x_d(t) = p_peça(t) + o(t)
e a velocidade ẋ_d = v_esteira + ȯ(t) entra como FEEDFORWARD. Sem ela (só K·e), o erro de regime
de uma rampa é e = v/K = 0,08/5 = 16 mm — o cordão sairia deslocado. Rodamos as duas versões.

O que revela sobre o robô: a "janela de trabalho" ao longo da esteira (onde o robô alcança a peça
com σ_min acima do limiar do DLS) — e daí a velocidade máxima de esteira para a tarefa caber nela.

    python -m cenarios.cenario3 [--video]
"""
import argparse
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from cenarios.nucleo import FIG, figura_tres_paineis, resumo, salvar_csv, simular
from cinematica.controle import ControladorRR
from cinematica.ikine import IKErro, ikine
from cinematica.jacobiana import jacobiana
from cinematica.manipulabilidade import indices
from cinematica.ur5e import Q_HOME
from simulacao.sim import AQUI, SimUR5e

CENA = os.path.join(AQUI, "celula.xml")
X_C, Z_TOPO, Y0_PECA, V_EST = -0.5, 0.18, -0.55, 0.08
BICO = 0.07                       # comprimento do bico (ponta a 7 cm do flange, ao longo de z da ferramenta)
H_COLA = BICO + 0.005             # flange 7,5 cm acima do topo → ponta a 5 mm da peça
R_CORDAO = 0.035
R_BAIXO = np.diag([1.0, -1.0, -1.0])
ESPERA = np.array([X_C, -0.30, 0.30])
T1, D_SYNC, D_COLA, D_REC = 1.8, 1.4, 4.0, 1.4
T2, T3 = T1 + D_SYNC, T1 + D_SYNC + D_COLA
T4 = T3 + D_REC
DURACAO = T4 + 1.0


def p_peca(t):
    return np.array([X_C, Y0_PECA + V_EST * t, Z_TOPO])


V_PECA = np.array([0.0, V_EST, 0.0])


def minjerk(t, t0, D):
    tau = np.clip((t - t0) / D, 0, 1)
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    sd = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / D if 0 < tau < 1 else 0.0
    return s, sd


O_INI = np.array([R_CORDAO, 0.0, H_COLA])
FIM = np.array([X_C, Y0_PECA + V_EST * T4 + 0.05, 0.30])


def referencia(t, feedforward=True):
    """x_d(t), ẋ_d(t) — orientação fixa (ferramenta para baixo)."""
    if t < T1:
        p, v = ESPERA.copy(), np.zeros(3)
    elif t < T2:                                    # B) sincroniza com a peça
        s, sd = minjerk(t, T1, D_SYNC)
        G = p_peca(t) + O_INI
        p = (1 - s) * ESPERA + s * G
        v = sd * (G - ESPERA) + s * V_PECA
    elif t < T3:                                    # C) cordão circular sobre a peça em movimento
        s, sd = minjerk(t, T2, D_COLA)
        phi, phid = 2 * np.pi * s, 2 * np.pi * sd
        o = np.array([R_CORDAO * np.cos(phi), R_CORDAO * np.sin(phi), H_COLA])
        p = p_peca(t) + o
        v = V_PECA + R_CORDAO * phid * np.array([-np.sin(phi), np.cos(phi), 0.0])
    elif t < T4:                                    # D) recua para ponto fixo
        s, sd = minjerk(t, T3, D_REC)
        E = p_peca(t) + O_INI
        p = (1 - s) * E + s * FIM
        v = (1 - s) * V_PECA + sd * (FIM - E)
    else:
        p, v = FIM.copy(), np.zeros(3)
    T = np.eye(4)
    T[:3, :3] = R_BAIXO
    T[:3, 3] = p
    vd = np.concatenate([v, np.zeros(3)]) if feedforward else np.zeros(6)
    return T, vd


class Cordao:
    """Cola depositada: pontos da ponta do bico gravados no referencial DA PEÇA (andam com ela)."""

    def __init__(self):
        self.rel = []

    def atualiza(self, sim, t, T_site):
        sim.d.mocap_pos[sim.m.body("peca").mocapid[0]] = p_peca(t) - [0, 0, 0.02]
        if T2 <= t <= T3:
            ponta = T_site[:3, 3] + BICO * T_site[:3, 2]
            self.rel.append(ponta - p_peca(t))

    def rastros(self, t):
        pts = [p_peca(t) + r for r in self.rel[::4]]
        return [(pts, (0.95, 0.95, 0.9, 1), 0.004)]


def janela_de_trabalho():
    """Ao longo da esteira (x = −0,5), com a ferramenta para baixo na altura de colagem:
    alcance, σ_min e |q̇| necessário por m/s de esteira."""
    ys = np.linspace(-0.95, 0.95, 191)
    qref, linhas = Q_HOME, []
    for y in ys:
        T = np.eye(4); T[:3, :3] = R_BAIXO; T[:3, 3] = [X_C, y, Z_TOPO + H_COLA]
        try:
            q = ikine(T, q_ref=qref, evitar_chao=True)
            qref = q
            J = jacobiana(q)
            ind = indices(J)
            qd_por_v = np.degrees(np.abs(np.linalg.solve(J, [0, 1, 0, 0, 0, 0])).max())
            linhas.append((y, 1, ind["sigma_min"], ind["w"], qd_por_v))
        except IKErro:
            linhas.append((y, 0, np.nan, np.nan, np.nan))
    return np.array(linhas)


def figura_janela(J, log, caminho, eps=0.06):
    y, ok, smin, w, qdv = J.T
    dentro = (ok > 0) & (smin > eps)
    ymin, ymax = y[dentro].min(), y[dentro].max()
    larg = ymax - ymin
    dur_tarefa = D_SYNC + D_COLA + D_REC
    fig, ax = plt.subplots(3, 1, figsize=(11, 8.5), sharex=True)
    ax[0].plot(y, smin, "C1", lw=2, label="σ_min (ferramenta para baixo, altura de colagem)")
    ax[0].axhline(eps, color="k", ls="--", lw=1, label=f"ε = {eps} (DLS começa a amortecer)")
    ax[0].set_ylabel("σ_min")
    ax[1].plot(y, w, "C2", lw=2, label="w")
    ax[1].set_ylabel("w")
    ax[2].plot(y, V_EST * qdv, "C0", lw=2, label=f"max |q̇_i| para seguir a esteira a {V_EST} m/s")
    ax[2].axhline(180, color="k", ls="--", lw=1, label="limite 180°/s")
    ax[2].set_yscale("log"); ax[2].set_ylabel("|q̇| necessário [°/s]")
    ax[2].set_xlabel("posição da peça ao longo da esteira, y [m]")
    y_usado = log["p"][:, 1]
    for a in ax:
        a.axvspan(ymin, ymax, color="g", alpha=0.08)
        a.axvspan(y[ok == 0].min() if (ok == 0).any() else ymin, ymin, color="r", alpha=0.0)
        a.axvspan(y_usado.min(), y_usado.max(), color="C0", alpha=0.15)
        a.grid(alpha=0.3); a.legend(fontsize=8, loc="upper right")
    ax[0].text(ymin, ax[0].get_ylim()[1] * 0.9, f"  janela útil: y ∈ [{ymin:.2f}, {ymax:.2f}] m ({larg:.2f} m)",
               fontsize=9, color="g", va="top")
    ax[1].text(y_usado.min(), ax[1].get_ylim()[1] * 0.1, "  trecho usado neste cenário", fontsize=8, color="C0")
    v_max = larg / dur_tarefa
    fig.suptitle(f"Cenário 3 — janela de trabalho ao longo da esteira. A tarefa (sincronizar + cordão + recuo) dura "
                 f"{dur_tarefa:.1f} s;\nela só cabe na janela se v_esteira ≤ {larg:.2f}/{dur_tarefa:.1f} ≈ "
                 f"{v_max:.2f} m/s (usamos {V_EST} m/s)", fontsize=10)
    fig.tight_layout()
    fig.savefig(caminho, dpi=110)
    plt.close(fig)
    np.savetxt(os.path.join(FIG, "cenario3_janela.csv"), J, delimiter=",", fmt="%.5g",
               header="y,alcancavel,sigma_min,w,qd_max_graus_s_por_m_s", comments="")
    print(f"janela útil y ∈ [{ymin:.2f}, {ymax:.2f}] m → v_esteira máx ≈ {v_max:.3f} m/s")
    return ymin, ymax, v_max


def erro_cordao(log, cordao_rel):
    """Erro do cordão no referencial da peça: distância da ponta ao círculo ideal (raio R, altura 5 mm)."""
    rel = np.array(cordao_rel)
    r = np.hypot(rel[:, 0], rel[:, 1])
    return 1e3 * np.abs(r - R_CORDAO), 1e3 * (rel[:, 2] - 0.005)


def main(video=False):
    sim = SimUR5e(CENA)
    T0, _ = referencia(0.0)
    q0 = ikine(T0, q_ref=Q_HOME, evitar_chao=True)
    logs, cordoes = {}, {}
    for ff in (True, False):
        nome = "com_ff" if ff else "sem_ff"
        cordao = Cordao()
        ren = None
        if video and ff:
            from simulacao.render import Renderizador, camera
            ren = Renderizador(sim, 640, 540, camera(lookat=(-0.45, -0.1, 0.22), distancia=1.35, azimute=215, elevacao=-30))
        log = simular(sim, ControladorRR(metodo="dls"), q0, lambda t: referencia(t, ff), DURACAO,
                      fps_video=30 if ren else 0, renderizador=ren, rastro=False,
                      atualiza_cena=cordao.atualiza, rastros_extra=cordao.rastros)
        logs[nome], cordoes[nome] = log, cordao.rel
        salvar_csv(log, f"cenario3_{nome}")
        resumo(log, f"cenário 3 / {nome}")
        er, ez = erro_cordao(log, cordao.rel)
        print(f"   cordão: erro radial máx {er.max():.2f} mm, médio {er.mean():.2f} mm | altura: {ez.min():.2f}…{ez.max():.2f} mm")
        if video and ff:
            from cenarios.video import video_lado_a_lado
            video_lado_a_lado(log, os.path.join(FIG, "cenario3.mp4"), "Cenário 3 — cola em peça sobre esteira (com feedforward)")

    marcas = [(T1, "início da sincronização", "g"), (T2, "início do cordão", "C0"),
              (T3, "fim do cordão", "C0"), (T4, "fim do recuo", "g")]
    figura_tres_paineis(logs["com_ff"], "Cenário 3 — cordão de cola sobre peça em esteira a 0,08 m/s "
                        "(resolved-rate com feedforward ẋ_d, DLS)", os.path.join(FIG, "cenario3_tres_paineis.png"),
                        marcas=marcas)

    # comparação com × sem feedforward
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.6))
    for nome, cor, rot in (("com_ff", "C0", "com feedforward ẋ_d"), ("sem_ff", "C3", "sem feedforward (só K·e)")):
        lg = logs[nome]
        ax[0].plot(lg["t"], 1e3 * lg["e_pos"], cor, lw=1.8, label=rot)
        rel = np.array(cordoes[nome])
        ax[1].plot(1e3 * rel[:, 0], 1e3 * rel[:, 1], cor, lw=2, label=rot)
    ax[0].axhline(1e3 * V_EST / 5.0, color="k", ls=":", lw=1, label="previsto sem ff: v/K = 16 mm")
    for tm, _, c in marcas:
        ax[0].axvline(tm, color=c, ls=":", lw=1)
    ax[0].set(xlabel="tempo [s]", ylabel="‖e_pos‖ medido [mm]", title="Erro de rastreamento")
    th = np.linspace(0, 2 * np.pi, 200)
    ax[1].plot(1e3 * R_CORDAO * np.cos(th), 1e3 * R_CORDAO * np.sin(th), "k--", lw=1, label="cordão ideal")
    ax[1].add_patch(plt.Rectangle((-50, -50), 100, 100, fill=False, ec="0.5", lw=1))
    ax[1].set(xlabel="x na peça [mm]", ylabel="y na peça [mm]", title="Cordão depositado (no referencial da PEÇA)",
              aspect="equal", xlim=(-60, 60), ylim=(-60, 60))
    for a in ax:
        a.grid(alpha=0.3); a.legend(fontsize=8)
    fig.suptitle("Cenário 3 — por que o feedforward ẋ_d é indispensável com alvo em movimento", fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "cenario3_feedforward.png"), dpi=110)
    plt.close(fig)

    figura_janela(janela_de_trabalho(), logs["com_ff"], os.path.join(FIG, "cenario3_janela.png"))
    return logs


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", action="store_true")
    main(ap.parse_args().video)
