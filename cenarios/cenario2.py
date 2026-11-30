"""Cenário 2 — passagem pela SINGULARIDADE DE PUNHO (q5 = 0, interna).

Reta de 35 cm (y: −0,40 → −0,05 m, x = −0,5 m, z = 0,3 m) com a ferramenta apontando para −y,
inclinada 1° em torno de x (orientação mantida). Em y ≈ −0,23 m a trajetória TANGENCIA a singularidade:
q5 chega a 1° de zero e o punho precisa "virar" q4 e q6 em ~180° num trecho de poucos mm.

Por que inclinar 1°? Sem a inclinação a reta CRUZA q5 = 0 exatamente e a velocidade desejada fica
dentro da imagem de J — a pseudo-inversa passa sem problema (q̇ ≈ 15°/s). Esse caso também é rodado
(`--exato`) e é discutido no relatório: o perigo não é a singularidade em si, é passar PERTO dela.

A MESMA referência é executada duas vezes:
    (a) pseudo-inversa pura   J⁺ = pinv(J)
    (b) DLS com λ variável    λ² = λ_max² (1 − (σ_min/ε)²)  para σ_min < ε
        ε = 0,06    → σ_min no cenário 1 (longe) fica em ~0,24; abaixo de 0,06 o κ passa de ~20
        λ_max = 0,08 → limita o ganho σ/(σ²+λ²) a 1/(2λ_max) ≈ 6 — escolhido pela varredura
                       (`--varredura`): com ε = 0,06, λ_max ≥ 0,04 nunca satura a velocidade e,
                       de 0,06 a 0,12, o erro máximo fica em 17–24 mm; 0,08 é o meio dessa faixa.
Ambos com o mesmo escalonamento por limite de velocidade (180°/s).

    python -m cenarios.cenario2 [--video]
"""
import argparse
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from cenarios.nucleo import FIG, figura_tres_paineis, resumo, reta, salvar_csv, simular
from cinematica.controle import ControladorRR
from cinematica.ikine import ikine
from cinematica.ur5e import Q_HOME
from simulacao.sim import SimUR5e

R_MENOS_Y = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])   # z da ferramenta = −y do mundo
INCLINACAO = np.radians(1.0)


def Rx(a):
    c, s_ = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s_], [0, s_, c]])
P0, P1 = [-0.5, -0.40, 0.30], [-0.5, -0.05, 0.30]
V_MAX, A_MAX = 0.05, 0.2
METODOS = {"pinv": "pseudo-inversa pura", "dls": "DLS (λ variável)"}


def montar(inclinacao=INCLINACAO):
    ref = reta(P0, P1, Rx(inclinacao) @ R_MENOS_Y, V_MAX, A_MAX, t_inicio=0.5)
    q0 = ikine(ref(0)[0], q_ref=Q_HOME, evitar_chao=True)
    return ref, q0


def figura_comparacao(logs, caminho):
    fig, ax = plt.subplots(5, 1, figsize=(12, 13), sharex=True, gridspec_kw={"hspace": 0.25})
    fig.subplots_adjust(top=0.94, bottom=0.05, left=0.09, right=0.97)
    estilos = {"pinv": dict(color="C3", lw=1.6), "dls": dict(color="C0", lw=2.0)}
    for m, log in logs.items():
        t = log["t"]
        lab = METODOS[m]
        ax[0].plot(t, np.degrees(np.abs(log["qd_bruto"]).max(axis=1)), label=f"{lab} — q̇ PEDIDO (antes do escalonamento)",
                   **estilos[m])
        ax[1].plot(t, np.degrees(log["qd"][:, 3]), ls="-", label=f"{lab} — q̇4 medido", **estilos[m])
        ax[1].plot(t, np.degrees(log["qd"][:, 5]), ls="--", label=f"{lab} — q̇6 medido", **estilos[m])
        ax[2].plot(t, 1e3 * log["e_pos"], label=f"{lab} — ‖e_pos‖", **estilos[m])
        ax[3].plot(t, log["e_rot"], label=f"{lab} — e_rot", **estilos[m])
        ax[4].plot(t, log["w"], label=f"{lab} — w(t)", **estilos[m])
        if m == "dls":
            b = ax[4].twinx()
            b.plot(t, log["lam"], "k:", lw=1.5, label="λ(t) do DLS")
            b.set_ylabel("λ"); b.set_ylim(0, 0.1); b.legend(loc="upper right", fontsize=8)
    ax[0].axhline(180, color="k", ls="--", lw=1, label="limite 180°/s")
    ax[0].set_yscale("log"); ax[0].set_ylim(1, 3e3); ax[0].set_ylabel("max_i |q̇_i| pedido [°/s]")
    ax[0].set_title("Pico de velocidade de junta pedida pelo controlador", loc="left", fontsize=10, fontweight="bold")
    for v in (180, -180):
        ax[1].axhline(v, color="k", ls="--", lw=1)
    ax[1].set_ylabel("q̇ punho [°/s]"); ax[1].set_ylim(-200, 200)
    ax[1].set_title("Juntas do punho (4 e 6) medidas no MuJoCo", loc="left", fontsize=10, fontweight="bold")
    ax[2].set_ylabel("‖e_pos‖ [mm]")
    ax[2].set_title("Erro de rastreamento (medido)", loc="left", fontsize=10, fontweight="bold")
    ax[3].set_ylabel("e_rot [°]")
    ax[4].set_ylabel("w"); ax[4].set_xlabel("tempo [s]"); ax[4].set_ylim(bottom=0)
    ax[4].set_title("Manipulabilidade", loc="left", fontsize=10, fontweight="bold")
    t_s = logs["dls"]["t"][np.argmin(logs["dls"]["sigma_min"])]
    for a in ax:
        a.axvline(t_s, color="m", ls=":", lw=1.5)
        a.grid(alpha=0.3)
        a.legend(fontsize=8, loc="upper left")
    ax[0].annotate("passagem a 1° da singularidade de punho", (t_s, 2), xytext=(5, 0),
                   textcoords="offset points", color="m", fontsize=8)
    fig.suptitle("Cenário 2 — mesma reta tangenciando a singularidade de punho: pseudo-inversa pura × DLS (mesmas escalas)", fontsize=12)
    fig.savefig(caminho, dpi=110)
    plt.close(fig)


def varredura_lambda():
    """Justificativa de λ: varre (λ_max, ε) na mesma reta e mede pico de q̇ pedido, tempo escalonado e erro."""
    sim = SimUR5e()
    ref, q0 = montar()
    linhas = []
    for eps in (0.03, 0.06):
        for lm in (0.01, 0.02, 0.03, 0.04, 0.06, 0.08, 0.12):
            log = simular(sim, ControladorRR(metodo="dls", lam_max=lm, eps=eps), q0, ref, ref.duracao + 1.0)
            r = resumo(log)
            linhas.append((eps, lm, r["qd_max_bruto_graus_s"], r["tempo_com_escalonamento_s"],
                           r["e_pos_max_mm"], r["e_rot_max_graus"]))
            print(f"ε={eps:.2f} λ_max={lm:.2f} | q̇ pedido máx {linhas[-1][2]:6.1f}°/s | escalonado {linhas[-1][3]:.3f} s"
                  f" | e_pos máx {linhas[-1][4]:6.2f} mm | e_rot máx {linhas[-1][5]:.3f}°")
    a = np.array(linhas)
    np.savetxt(os.path.join(FIG, "cenario2_varredura_lambda.csv"), a, delimiter=",", fmt="%.5g",
               header="eps,lambda_max,qd_pedido_max_graus_s,tempo_escalonado_s,e_pos_max_mm,e_rot_max_graus",
               comments="")
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.2))
    for eps, mk in ((0.03, "s--"), (0.06, "o-")):
        m = a[:, 0] == eps
        ax[0].plot(a[m, 1], a[m, 2], mk, label=f"ε = {eps}")
        ax[1].plot(a[m, 1], a[m, 4], mk, label=f"ε = {eps}")
    ax[0].axhline(180, color="k", ls="--", lw=1, label="limite 180°/s")
    ax[0].set(xlabel="λ_max", ylabel="max |q̇| pedido [°/s]", title="Pico de velocidade pedida")
    ax[1].set(xlabel="λ_max", ylabel="erro máx. de posição [mm]", title="Erro máximo de rastreamento")
    ax[1].axhline(resumo(simular(sim, ControladorRR(metodo="pinv"), q0, ref, ref.duracao + 1.0))["e_pos_max_mm"],
                  color="C3", ls=":", label="pseudo-inversa pura")
    for x in ax:
        x.grid(alpha=0.3); x.legend(fontsize=8)
    fig.suptitle("Cenário 2 — escolha de λ: com ε = 0,06, λ_max ≥ 0,04 nunca pede mais que 180°/s; "
                 "entre 0,06 e 0,12 o erro fica em 17–24 mm. λ pequeno é PIOR (amortece só em parte: o punho hesita)",
                 fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "cenario2_varredura_lambda.png"), dpi=110)
    plt.close(fig)


def caso_exato():
    """Controle: reta SEM inclinação, cruzando q5 = 0 exatamente, só com pseudo-inversa."""
    sim = SimUR5e()
    ref, q0 = montar(0.0)
    log = simular(sim, ControladorRR(metodo="pinv"), q0, ref, ref.duracao + 1.0)
    salvar_csv(log, "cenario2_exato_pinv")
    resumo(log, "cenário 2 / cruzamento exato / pinv")
    return log


def main(video=False):
    sim = SimUR5e()
    ref, q0 = montar()
    dur = ref.duracao + 1.0
    logs, tabela = {}, []
    for m in METODOS:
        ren = None
        if video:
            from simulacao.render import Renderizador, camera
            ren = Renderizador(sim, 640, 540, camera(lookat=(-0.5, -0.25, 0.35), distancia=1.25, azimute=300, elevacao=-22))
        log = simular(sim, ControladorRR(metodo=m), q0, ref, dur, fps_video=30 if video else 0, renderizador=ren)
        logs[m] = log
        salvar_csv(log, f"cenario2_{m}")
        r = resumo(log, f"cenário 2 / {m}")
        tabela.append((m, r))
        figura_tres_paineis(log, f"Cenário 2 — passagem pela singularidade de punho — {METODOS[m]}",
                            os.path.join(FIG, f"cenario2_{m}_tres_paineis.png"))
        if video:
            from cenarios.video import video_lado_a_lado
            video_lado_a_lado(log, os.path.join(FIG, f"cenario2_{m}.mp4"), f"Cenário 2 — {METODOS[m]}")
    figura_comparacao(logs, os.path.join(FIG, "cenario2_pinv_vs_dls.png"))
    with open(os.path.join(FIG, "cenario2_resumo.csv"), "w") as f:
        chaves = list(tabela[0][1])
        f.write("metodo," + ",".join(chaves) + "\n")
        for m, r in tabela:
            f.write(m + "," + ",".join(f"{r[k]:.6g}" for k in chaves) + "\n")
    return logs


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", action="store_true")
    ap.add_argument("--exato", action="store_true", help="roda também o caso de cruzamento exato")
    ap.add_argument("--varredura", action="store_true", help="varre λ_max e ε (justificativa de λ)")
    a = ap.parse_args()
    main(a.video)
    if a.exato:
        caso_exato()
    if a.varredura:
        varredura_lambda()
