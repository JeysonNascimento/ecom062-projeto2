"""Interface fina com o MuJoCo: carrega a cena, impõe q̇ pelos atuadores de velocidade e
lê o que foi MEDIDO no simulador (qpos, qvel, pose e velocidade do site do flange)."""
import os

import mujoco
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
CENA_VEL = os.path.join(AQUI, "scene_vel.xml")
CENA_ORIGINAL = os.path.join(AQUI, "scene.xml")
SITE = "attachment_site"


class SimUR5e:
    def __init__(self, cena=CENA_VEL):
        self.m = mujoco.MjModel.from_xml_path(cena)
        self.d = mujoco.MjData(self.m)
        self.sid = self.m.site(SITE).id
        self.alvo = self.m.body("alvo").mocapid[0] if self.m.nmocap else None
        self.dt = self.m.opt.timestep
        self._jacp = np.zeros((3, self.m.nv))
        self._jacr = np.zeros((3, self.m.nv))

    # ---------- estado ----------
    def reset(self, q):
        mujoco.mj_resetData(self.m, self.d)
        self.d.qpos[:6] = q
        self.d.qvel[:] = 0
        self.d.ctrl[:] = 0
        mujoco.mj_forward(self.m, self.d)

    def q(self):
        return self.d.qpos[:6].copy()

    def qd(self):
        return self.d.qvel[:6].copy()

    def pose_site(self):
        """T 4×4 do flange medida no simulador."""
        T = np.eye(4)
        T[:3, :3] = self.d.site_xmat[self.sid].reshape(3, 3)
        T[:3, 3] = self.d.site_xpos[self.sid]
        return T

    def jacobiana_mujoco(self):
        """Jacobiana [linear; angular] do site, calculada pelo próprio MuJoCo (mundo)."""
        mujoco.mj_jacSite(self.m, self.d, self._jacp, self._jacr, self.sid)
        return np.vstack([self._jacp[:, :6], self._jacr[:, :6]]).copy()

    def vel_site(self):
        """[v; ω] medidos do flange (J_mujoco · qvel medido)."""
        return self.jacobiana_mujoco() @ self.d.qvel[:6]

    # ---------- atuação ----------
    def comanda_velocidade(self, qd_cmd):
        """Modo velocidade: ctrl = q̇ desejado (o atuador aplica τ = kv (q̇_cmd − q̇))."""
        self.d.ctrl[:6] = qd_cmd

    def passo(self, n=1):
        mujoco.mj_step(self.m, self.d, nstep=n)

    def move_alvo(self, p):
        if self.alvo is not None:
            self.d.mocap_pos[self.alvo] = p

    def posiciona(self, q):
        """Coloca o robô em q (cinemático, sem dinâmica) — usado na validação da Parte A."""
        self.d.qpos[:6] = q
        self.d.qvel[:] = 0
        mujoco.mj_forward(self.m, self.d)
