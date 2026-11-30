"""Cenário 1 — movimento cartesiano a velocidade controlada, longe de singularidades.

"Cordão de solda": o flange percorre uma reta de 60 cm (y: −0,30 → +0,30 m, x = −0,5 m, z = 0,3 m)
com a ferramenta apontando para baixo (orientação mantida), perfil TRAPEZOIDAL
(v_max = 0,10 m/s, a_max = 0,25 m/s²). Controle: resolved-rate com DLS, K = 5 s⁻¹.

    python -m cenarios.cenario1            # figura + CSV
    python -m cenarios.cenario1 --video    # também grava figuras/cenario1.mp4 (robô ao lado dos gráficos)
"""
import argparse
import os

import numpy as np

from cenarios.nucleo import FIG, figura_tres_paineis, resumo, reta, salvar_csv, simular
from cinematica.controle import ControladorRR
from cinematica.ikine import ikine
from cinematica.ur5e import Q_HOME
from simulacao.sim import SimUR5e

R_BAIXO = np.diag([1.0, -1.0, -1.0])        # z da ferramenta = −z do mundo
P0, P1 = [-0.5, -0.30, 0.30], [-0.5, 0.30, 0.30]
V_MAX, A_MAX = 0.10, 0.25


def montar():
    ref = reta(P0, P1, R_BAIXO, V_MAX, A_MAX, t_inicio=0.5)
    T0, _ = ref(0)
    q0 = ikine(T0, q_ref=Q_HOME, evitar_chao=True)
    return ref, q0


def main(video=False):
    sim = SimUR5e()
    ref, q0 = montar()
    dur = ref.duracao + 0.8
    ren = None
    if video:
        from simulacao.render import Renderizador, camera
        ren = Renderizador(sim, 640, 540, camera(lookat=(-0.4, -0.1, 0.3), distancia=1.6, azimute=220, elevacao=-30))
    log = simular(sim, ControladorRR(metodo="dls"), q0, ref, dur, fps_video=30 if video else 0, renderizador=ren)
    salvar_csv(log, "cenario1")
    resumo(log, "cenário 1")
    figura_tres_paineis(log, "Cenário 1 — reta de 60 cm com perfil trapezoidal (v_max = 0,10 m/s), ferramenta para baixo, DLS",
                        os.path.join(FIG, "cenario1_tres_paineis.png"))
    if video:
        from cenarios.video import video_lado_a_lado
        video_lado_a_lado(log, os.path.join(FIG, "cenario1.mp4"), "Cenário 1 — reta com perfil trapezoidal")
    return log


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", action="store_true")
    main(ap.parse_args().video)
