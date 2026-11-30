"""Renderização offscreen (EGL) com setas e rastros desenhados na cena — para figuras e vídeos."""
import mujoco
import numpy as np


def camera(lookat=(-0.2, -0.1, 0.35), distancia=2.0, azimute=135, elevacao=-20):
    cam = mujoco.MjvCamera()
    cam.lookat[:] = lookat
    cam.distance, cam.azimuth, cam.elevation = distancia, azimute, elevacao
    return cam


def _add_geom(scn, tipo, size, pos, mat, rgba):
    if scn.ngeom >= scn.maxgeom:
        return
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(g, tipo, np.asarray(size, float), np.asarray(pos, float),
                        np.asarray(mat, float).ravel(), np.asarray(rgba, np.float32))
    scn.ngeom += 1


def seta(scn, origem, vetor, rgba=(1, 0.2, 0.2, 1), largura=0.012):
    g_idx = scn.ngeom
    if g_idx >= scn.maxgeom:
        return
    _add_geom(scn, mujoco.mjtGeom.mjGEOM_ARROW, [0, 0, 0], [0, 0, 0], np.eye(3), rgba)
    mujoco.mjv_connector(scn.geoms[g_idx], mujoco.mjtGeom.mjGEOM_ARROW, largura,
                         np.asarray(origem, float), np.asarray(origem, float) + np.asarray(vetor, float))


def rastro(scn, pontos, rgba=(1, 0.8, 0.1, 1), raio=0.004):
    for p in pontos:
        _add_geom(scn, mujoco.mjtGeom.mjGEOM_SPHERE, [raio, 0, 0], p, np.eye(3), rgba)


class Renderizador:
    def __init__(self, sim, largura=640, altura=480, cam=None):
        self.sim = sim
        self.r = mujoco.Renderer(sim.m, altura, largura)
        self.cam = cam if cam is not None else camera()

    def quadro(self, setas=(), rastros=()):
        self.r.update_scene(self.sim.d, self.cam)
        for s in setas:
            seta(self.r.scene, *s)
        for rs in rastros:
            rastro(self.r.scene, *rs)
        return self.r.render().copy()
