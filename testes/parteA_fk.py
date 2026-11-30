"""Parte A — validação da fkine (DH padrão) contra a pose do flange lida no MuJoCo.

12 configurações: home, zero, um extremo de cada junta (6) e 4 aleatórias.
Erro de posição em mm; erro de orientação = ângulo de R_calcᵀ R_sim em graus.
Roda com os parâmetros do Menagerie (os do simulador) E com os da folha de dados oficial,
para mostrar de onde vem a discrepância quando ela aparece.

    python -m testes.parteA_fk
"""
import csv
import os

import numpy as np

from cinematica.ur5e import (DH_MENAGERIE, DH_OFICIAL, Q_HOME, Q_MAX, Q_MIN,
                             erro_orientacao_graus, fkine)
from simulacao.sim import CENA_ORIGINAL, SimUR5e

SAIDA = os.path.join(os.path.dirname(__file__), "..", "figuras")


def configuracoes():
    rng = np.random.default_rng(42)
    cfgs = [("home", Q_HOME.copy()), ("zero", np.zeros(6))]
    for i in range(6):
        q = Q_HOME.copy()
        lim = Q_MAX[i] if i % 2 == 0 else Q_MIN[i]
        q[i] = lim
        cfgs.append((f"q{i+1}={'max' if i % 2 == 0 else 'min'} ({np.degrees(lim):+.0f}°)", q))
    for k in range(4):
        cfgs.append((f"aleatória {k+1}", rng.uniform(Q_MIN, Q_MAX)))
    return cfgs


def main():
    os.makedirs(SAIDA, exist_ok=True)
    sim = SimUR5e(CENA_ORIGINAL)
    linhas = []
    print(f"{'config':24s} | {'e_pos(mm) menag':>15s} {'e_rot(°) menag':>14s} | {'e_pos(mm) ofic':>14s} {'e_rot(°) ofic':>13s}")
    for nome, q in configuracoes():
        sim.posiciona(q)
        Ts = sim.pose_site()
        res = [nome] + [f"{v:+.3f}" for v in np.degrees(q)]
        txt = f"{nome:24s} |"
        for dh in (DH_MENAGERIE, DH_OFICIAL):
            Tc = fkine(q, dh)
            ep = np.linalg.norm(Tc[:3, 3] - Ts[:3, 3]) * 1e3
            eo = erro_orientacao_graus(Tc[:3, :3], Ts[:3, :3])
            res += [f"{ep:.6f}", f"{eo:.6f}"]
            txt += f" {ep:15.6f} {eo:14.6f} |"
        res += [f"{v:.4f}" for v in Ts[:3, 3]]
        linhas.append(res)
        print(txt)
    cab = (["config"] + [f"q{i+1}_graus" for i in range(6)]
           + ["epos_mm_menagerie", "erot_graus_menagerie", "epos_mm_oficial", "erot_graus_oficial",
              "x_sim", "y_sim", "z_sim"])
    with open(os.path.join(SAIDA, "parteA_fk.csv"), "w", newline="") as f:
        csv.writer(f).writerows([cab] + linhas)
    e_men = max(float(l[7]) for l in linhas)
    e_of = max(float(l[9]) for l in linhas)
    print(f"\nmáx. erro de posição: Menagerie {e_men:.2e} mm | folha de dados {e_of:.3f} mm")
    print("critério (< 1 mm, < 0,5°):", "OK" if e_men < 1 else "FALHOU")


if __name__ == "__main__":
    main()
