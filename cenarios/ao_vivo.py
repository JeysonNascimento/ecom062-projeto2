"""Demonstração AO VIVO no viewer interativo do MuJoCo (para gravar a tela no vídeo).

    python -m cenarios.ao_vivo 1            # cenário 1
    python -m cenarios.ao_vivo 2 --pinv     # cenário 2 com pseudo-inversa pura
    python -m cenarios.ao_vivo 2            # cenário 2 com DLS
    python -m cenarios.ao_vivo 3            # cenário 3 (célula com esteira); --sem-ff desliga o feedforward
    python -m cenarios.ao_vivo sing         # passeia pelas 3 singularidades da Parte C (3 s cada)

O laço roda em tempo real (1 passo de 2 ms por passo de simulação) e repete a trajetória.
"""
import argparse
import time

import mujoco
import mujoco.viewer
import numpy as np

from cinematica.controle import ControladorRR
from simulacao.sim import SimUR5e


def rodar_cenario(num, metodo, feedforward=True):
    from cenarios import cenario1, cenario2, cenario3
    atualiza = None
    if num == 3:
        from cinematica.ikine import ikine
        from cinematica.ur5e import Q_HOME

        def ref(t):
            return cenario3.referencia(t, feedforward)
        ref.duracao = cenario3.DURACAO - 1.0
        q0 = ikine(ref(0.0)[0], q_ref=Q_HOME, evitar_chao=True)
        sim = SimUR5e(cenario3.CENA)
        atualiza = cenario3.Cordao().atualiza
    else:
        mod = {1: cenario1, 2: cenario2}[num]
        ref, q0 = mod.montar()
        sim = SimUR5e()
    ctrl = ControladorRR(metodo=metodo)
    sim.reset(q0)
    with mujoco.viewer.launch_passive(sim.m, sim.d) as v:
        t0 = time.perf_counter()
        t = 0.0
        while v.is_running():
            if t > ref.duracao + 1.0:          # recomeça
                sim.reset(q0)
                t, t0 = 0.0, time.perf_counter()
            T_d, v_d = ref(t)
            if atualiza is not None:
                atualiza(sim, t, sim.pose_site())
            qd, info = ctrl(sim.q(), T_d, v_d)
            sim.comanda_velocidade(qd)
            sim.move_alvo(T_d[:3, 3])
            sim.passo()
            t += sim.dt
            v.sync()
            atraso = t - (time.perf_counter() - t0)
            if atraso > 0:
                time.sleep(atraso)


def passeio_singularidades():
    from testes.parteC_jacobiana import SINGULARES
    sim = SimUR5e()
    with mujoco.viewer.launch_passive(sim.m, sim.d) as v:
        while v.is_running():
            for nome, (q, tipo, fis) in SINGULARES.items():
                print(f"{nome} [{tipo}] — {fis}")
                sim.posiciona(q)
                fim = time.time() + 3
                while time.time() < fim and v.is_running():
                    v.sync()
                    time.sleep(0.02)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("qual", choices=["1", "2", "3", "sing"])
    ap.add_argument("--pinv", action="store_true", help="usa pseudo-inversa pura em vez de DLS")
    ap.add_argument("--sem-ff", action="store_true", help="cenário 3 sem feedforward da esteira")
    a = ap.parse_args()
    if a.qual == "sing":
        passeio_singularidades()
    else:
        rodar_cenario(int(a.qual), "pinv" if a.pinv else "dls", feedforward=not a.sem_ff)
