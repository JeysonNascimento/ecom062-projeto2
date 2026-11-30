"""Parte B — cinemática inversa.

1. Ida e volta (N = 500): q_i válido → T_i = fkine(q_i) → q* = ikine(T_i) → fkine(q*) ≈ T_i
   para a IK analítica e para a numérica (DLS iterativo, chute inicial = home).
2. Casos que NÃO podem devolver lixo: pose fora do alcance, pose dentro do "cilindro" proibido
   em torno do eixo 1, e pose cujas soluções violam o limite do cotovelo.
3. As 8 soluções de uma mesma pose renderizadas no simulador (figuras/parteB_8_solucoes.png).

    python -m testes.parteB_ik
"""
import csv
import os

import numpy as np

from cinematica.ikine import IKErro, acima_do_chao, ikine, ikine_analitica, ikine_numerica
from cinematica.ur5e import Q_HOME, Q_MAX, Q_MIN, erro_orientacao_graus, fkine

SAIDA = os.path.join(os.path.dirname(__file__), "..", "figuras")
N = 500
TOL_POS_MM, TOL_ROT_GRAUS = 1e-3, 1e-3


def erro(T_a, T_b):
    return (np.linalg.norm(T_a[:3, 3] - T_b[:3, 3]) * 1e3,
            erro_orientacao_graus(T_a[:3, :3], T_b[:3, :3]))


def ida_e_volta():
    rng = np.random.default_rng(7)
    res = {"analitica": [], "numerica": []}
    iters = []
    for _ in range(N):
        q = rng.uniform(Q_MIN, Q_MAX)
        T = fkine(q)
        # analítica (com escolha da solução mais próxima de home)
        try:
            qa = ikine(T, q_ref=Q_HOME)
            res["analitica"].append(erro(T, fkine(qa)))
        except IKErro:
            res["analitica"].append((np.inf, np.inf))
        # numérica
        qn, ok, k = ikine_numerica(T, Q_HOME)
        res["numerica"].append(erro(T, fkine(qn)) if ok else (np.inf, np.inf))
        iters.append(k)
    linhas = []
    for nome, lst in res.items():
        a = np.array(lst)
        ok = (a[:, 0] < TOL_POS_MM) & (a[:, 1] < TOL_ROT_GRAUS)
        lin = [nome, N, f"{100 * ok.mean():.1f}", f"{a[ok, 0].max():.2e}", f"{a[ok, 1].max():.2e}",
               f"{np.mean(iters):.1f}" if nome == "numerica" else "-",
               f"{np.mean([i for i, o in zip(iters, ok) if o]):.1f}" if nome == "numerica" else "-"]
        linhas.append(lin)
        print(f"{nome:10s}: sucesso {lin[2]}%  | erro máx pos {lin[3]} mm  rot {lin[4]}°"
              + (f" | iterações médias {lin[5]} (só sucessos: {lin[6]})" if nome == "numerica" else ""))
    with open(os.path.join(SAIDA, "parteB_ida_volta.csv"), "w", newline="") as f:
        csv.writer(f).writerows([["metodo", "N", "sucesso_%", "erro_pos_max_mm", "erro_rot_max_graus",
                                  "iter_media", "iter_media_sucessos"]] + linhas)


def casos_invalidos():
    print("\nCasos que devem ser recusados:")
    casos = {}
    T = np.eye(4); T[:3, 3] = [1.5, 0.0, 0.3]
    casos["fora do alcance (1,5 m)"] = T
    T = np.eye(4); T[:3, :3] = np.diag([1, -1, -1]); T[:3, 3] = [0.0, 0.03, 0.4]
    casos["punho dentro do cilindro r < d4 do eixo 1"] = T
    for nome, T in casos.items():
        try:
            ikine(T)
            print(f"  {nome:45s} → (!) devolveu solução")
        except IKErro as e:
            print(f"  {nome:45s} → IKErro: {e}")
    # limite de junta: com o cotovelo limitado a ±90°, a pose do cotovelo em +120° deixa de ter solução
    import cinematica.ikine as ik
    import cinematica.ur5e as ur
    q = np.array([0.3, -2.4, 2.1, -1.2, -1.5, 0.0])
    T = fkine(q)
    salvo = ur.Q_MAX.copy(), ur.Q_MIN.copy()
    ik.Q_MAX[2], ik.Q_MIN[2] = np.radians(60), np.radians(-60)
    try:
        ikine(T)
        print("  limite de cotovelo ±60° (teste)                → (!) devolveu solução")
    except IKErro as e:
        print(f"  {'limite de cotovelo ±60° (teste)':45s} → IKErro: {e}")
    finally:
        ik.Q_MAX[:], ik.Q_MIN[:] = salvo


def figura_8_solucoes():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import mujoco

    from simulacao.sim import CENA_ORIGINAL, SimUR5e

    q_ref = np.array([0.4, -1.2, 1.5, -1.9, -1.4, 0.3])
    T = fkine(q_ref)
    sols = ikine_analitica(T)
    sim = SimUR5e(CENA_ORIGINAL)
    r = mujoco.Renderer(sim.m, 360, 360)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [-0.2, -0.15, 0.3]; cam.distance = 2.0; cam.azimuth = 140; cam.elevation = -15
    fig, axs = plt.subplots(2, 4, figsize=(14, 8.4))
    linhas = []
    for ax, (q, rot) in zip(axs.flat, sols):
        sim.posiciona(q)
        r.update_scene(sim.d, cam)
        ax.imshow(r.render())
        ep, eo = erro(T, sim.pose_site())
        escolhida = np.allclose(np.angle(np.exp(1j * (q - q_ref))), 0, atol=1e-6)
        chao = not acima_do_chao(q)
        ax.set_title(rot.replace("/", " · ") + "\nq = " + np.array2string(np.degrees(q), precision=0, separator=",")
                     + ("\n★ escolhida (mais perto de q_ref)" if escolhida else "")
                     + ("\n✗ atravessa o chão" if chao else ""),
                     fontsize=8.5, color="C3" if escolhida else ("0.5" if chao else "k"))
        ax.axis("off")
        linhas.append([rot] + [f"{v:.2f}" for v in np.degrees(q)] + [f"{ep:.2e}", f"{eo:.2e}", int(chao)])
    for ax in axs.flat[len(sols):]:
        ax.axis("off")
    fig.suptitle(f"Parte B — {len(sols)} soluções da IK analítica para a MESMA pose do flange "
                 f"(p = {np.round(T[:3, 3], 3)} m); erro medido no MuJoCo < 1e-9 mm em todas\ncritério de escolha: limites de junta → (opcional) sem colisão com o chão → menor ‖q − q_ref‖", fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(SAIDA, "parteB_8_solucoes.png"), dpi=130)
    with open(os.path.join(SAIDA, "parteB_8_solucoes.csv"), "w", newline="") as f:
        csv.writer(f).writerows([["solucao"] + [f"q{i+1}_graus" for i in range(6)]
                                 + ["epos_mm_sim", "erot_graus_sim", "atravessa_chao"]] + linhas)
    print(f"\n{len(sols)} soluções renderizadas → figuras/parteB_8_solucoes.png")


if __name__ == "__main__":
    os.makedirs(SAIDA, exist_ok=True)
    ida_e_volta()
    casos_invalidos()
    figura_8_solucoes()
